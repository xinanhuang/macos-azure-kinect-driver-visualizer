/* kinect_colord: the Azure Kinect DK colour camera (USB 045e:097d) through
 * AVFoundation, served on a Unix-domain socket. Optional companion of
 * kinect_depthd; the two run as separate processes.
 *
 * The camera is selected only by its USB IDs: AVFoundation model ID
 * "UVC Camera VendorID_1118 ProductID_2429" (0x045e, 0x097d). If it is not
 * found, the program exits; it never falls back to another camera.
 * No TCP/IP listener: the only endpoint is OUTDIR/kinect_color.sock (owner only).
 *
 * macOS asks for camera permission per app. Run it from a terminal app that
 * has (or may ask for) Camera access in System Settings > Privacy & Security >
 * Camera. Started from an SSH session it is refused (exit code 10).
 *
 * Usage: kinect_colord OUTDIR [--fps 30|15|5] [--list]
 *   1280x720 NV12 (the camera's 720p mode; intrinsics.json has its calibration).
 *
 * Frame record (socket reply), little endian:
 *   u64 magic 'KK4COL01' (COLOR_MAGIC), u64 sequence (from 1),
 *   u64 host_monotonic_ns (capture time, mach host clock), u64 host_unix_ns (capture time, CLOCK_REALTIME),
 *   u32 width (1280), u32 height (720), u32 format ('NV12' = 0x3231564e), u32 flags (0)
 *   then Y[height][width], then interleaved CbCr[height/2][width] (video range, BT.709). Header is 48 bytes.
 * Socket protocol: client sends 'F' + u64 min_sequence; reply as kinect_depthd
 * (waits up to 2 s; u64 0 if no frame yet). Several clients at once (up to 8).
 *
 * Writes OUTDIR/color_status.json once a second.
 */
#import <AVFoundation/AVFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#include <errno.h>
#include <mach/mach_time.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define CW 1280
#define CH 720
#define COLOR_MAGIC 0x31304c4f43344b4bULL /* "KK4COL01" little endian */
#define HEADER_BYTES 48
#define RECORD_BYTES (HEADER_BYTES + CW * CH * 3 / 2)
#define MAX_CLIENTS 8
static NSString *const KINECT_COLOR_MODEL = @"UVC Camera VendorID_1118 ProductID_2429";

static volatile sig_atomic_t stopping;
static pthread_mutex_t pub_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pub_cond = PTHREAD_COND_INITIALIZER;
static uint8_t *published;
static uint64_t published_seq;
static int listen_fd = -1;
static pthread_mutex_t clients_lock = PTHREAD_MUTEX_INITIALIZER;
static int clients;
static char out_dir[1024];

static uint64_t unix_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static uint64_t host_ns(uint64_t mach)
{
    static mach_timebase_info_data_t tb;
    if (tb.denom == 0) mach_timebase_info(&tb);
    return mach * tb.numer / tb.denom;
}

static bool write_file(const char *name, const void *data, size_t size)
{
    char path[2048], tmp[2048];
    snprintf(path, sizeof(path), "%s/%s", out_dir, name);
    snprintf(tmp, sizeof(tmp), "%s/%s.tmp", out_dir, name);
    FILE *f = fopen(tmp, "wb");
    if (!f) return false;
    bool ok = fwrite(data, 1, size, f) == size;
    if (fclose(f) != 0) ok = false;
    return ok && rename(tmp, path) == 0;
}

static void put_u64(uint8_t *p, uint64_t v) { memcpy(p, &v, 8); }
static void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

/* ---- capture ---- */
@interface Grabber : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
{
  @public
    uint64_t frames, bad, win_frames;
}
@end

@implementation Grabber
- (void)captureOutput:(AVCaptureOutput *)output
    didOutputSampleBuffer:(CMSampleBufferRef)sample
           fromConnection:(AVCaptureConnection *)connection
{
    (void)output;
    (void)connection;
    CVPixelBufferRef pb = CMSampleBufferGetImageBuffer(sample);
    if (!pb || CVPixelBufferGetWidth(pb) != CW || CVPixelBufferGetHeight(pb) != CH ||
        CVPixelBufferGetPlaneCount(pb) != 2)
    {
        bad++;
        return;
    }
    /* presentation time is on the host clock: turn it into capture times */
    CMTime pts = CMSampleBufferGetPresentationTimeStamp(sample);
    uint64_t now_mono = host_ns(mach_absolute_time()), now_unix = unix_ns();
    uint64_t cap_mono = now_mono;
    if (CMTIME_IS_NUMERIC(pts))
    {
        double s = CMTimeGetSeconds(pts);
        if (s > 0 && s * 1e9 <= (double)now_mono && (double)now_mono - s * 1e9 < 1e9) cap_mono = (uint64_t)(s * 1e9);
    }
    uint64_t cap_unix = now_unix - (now_mono - cap_mono);

    CVPixelBufferLockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    pthread_mutex_lock(&pub_lock);
    uint8_t *rec = published;
    put_u64(rec, COLOR_MAGIC);
    put_u64(rec + 8, frames + 1);
    put_u64(rec + 16, cap_mono);
    put_u64(rec + 24, cap_unix);
    put_u32(rec + 32, CW);
    put_u32(rec + 36, CH);
    put_u32(rec + 40, 0x3231564eu);
    put_u32(rec + 44, 0);
    for (size_t plane = 0; plane < 2; plane++)
    {
        const uint8_t *src = CVPixelBufferGetBaseAddressOfPlane(pb, plane);
        size_t stride = CVPixelBufferGetBytesPerRowOfPlane(pb, plane);
        size_t rows = plane ? CH / 2 : CH;
        uint8_t *dst = rec + HEADER_BYTES + (plane ? (size_t)CW * CH : 0);
        for (size_t r = 0; r < rows; r++) memcpy(dst + r * CW, src + r * stride, CW);
    }
    published_seq = ++frames;
    win_frames++;
    pthread_cond_broadcast(&pub_cond);
    pthread_mutex_unlock(&pub_lock);
    CVPixelBufferUnlockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
}
@end

/* ---- socket server (same protocol as kinect_depthd) ---- */
static bool send_all(int fd, const void *data, size_t size)
{
    const uint8_t *p = data;
    while (size)
    {
        ssize_t n = send(fd, p, size, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        p += n;
        size -= (size_t)n;
    }
    return true;
}

static bool recv_all(int fd, void *data, size_t size)
{
    uint8_t *p = data;
    while (size)
    {
        ssize_t n = recv(fd, p, size, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        p += n;
        size -= (size_t)n;
    }
    return true;
}

static void *client_thread(void *arg)
{
    int fd = (int)(intptr_t)arg;
    uint8_t *copy = malloc(RECORD_BYTES);
    struct timeval tv = {2, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
    while (copy && !stopping)
    {
        uint8_t cmd;
        uint64_t min_seq;
        if (!recv_all(fd, &cmd, 1) || cmd != 'F' || !recv_all(fd, &min_seq, 8)) break;
        pthread_mutex_lock(&pub_lock);
        struct timespec deadline;
        clock_gettime(CLOCK_REALTIME, &deadline);
        deadline.tv_sec += 2;
        while (!stopping && published_seq < min_seq)
            if (pthread_cond_timedwait(&pub_cond, &pub_lock, &deadline) == ETIMEDOUT) break;
        bool have = published_seq > 0;
        if (have) memcpy(copy, published, RECORD_BYTES);
        pthread_mutex_unlock(&pub_lock);
        uint64_t zero = 0;
        if (!(have ? send_all(fd, copy, RECORD_BYTES) : send_all(fd, &zero, 8))) break;
    }
    free(copy);
    close(fd);
    pthread_mutex_lock(&clients_lock);
    clients--;
    pthread_mutex_unlock(&clients_lock);
    return NULL;
}

static void *server_thread(void *arg)
{
    (void)arg;
    while (!stopping)
    {
        struct pollfd pfd = {listen_fd, POLLIN, 0};
        if (poll(&pfd, 1, 200) <= 0) continue;
        int fd = accept(listen_fd, NULL, NULL);
        if (fd < 0) continue;
        pthread_mutex_lock(&clients_lock);
        bool room = clients < MAX_CLIENTS;
        if (room) clients++;
        pthread_mutex_unlock(&clients_lock);
        pthread_t t;
        if (room && pthread_create(&t, NULL, client_thread, (void *)(intptr_t)fd) == 0)
        {
            pthread_detach(t);
            continue;
        }
        if (room)
        {
            pthread_mutex_lock(&clients_lock);
            clients--;
            pthread_mutex_unlock(&clients_lock);
        }
        close(fd);
    }
    return NULL;
}

/* macOS limits Unix socket paths to 103 bytes. If OUTDIR/name is longer, the
 * socket is bound in the per-user temporary folder (mode 0700) and OUTDIR/name
 * becomes a symlink to it; clients that hit the limit connect to the target. */
static int bind_socket(const char *dir, const char *name, char *path, size_t path_size, char *bound,
                       size_t bound_size)
{
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(path, path_size, "%s/%s", dir, name);
    snprintf(bound, bound_size, "%s", path);
    if (strlen(path) >= sizeof(addr.sun_path))
    {
        char tmp[1024];
        size_t n = confstr(_CS_DARWIN_USER_TEMP_DIR, tmp, sizeof(tmp));
        if (n < 2 || n > sizeof(tmp)) return -1;
        uint32_t h = 2166136261u; /* FNV-1a of the public path: one socket per OUTDIR */
        for (const char *c = path; *c; c++) h = (h ^ (uint8_t)*c) * 16777619u;
        snprintf(bound, bound_size, "%s%sk4a-%08x-%s", tmp, tmp[n - 2] == '/' ? "" : "/", h, name);
        if (strlen(bound) >= sizeof(addr.sun_path)) return -1;
    }
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", bound);
    unlink(path);
    if (strcmp(bound, path) != 0) unlink(bound);
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    mode_t old = umask(077);
    bool ok = bind(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0 && listen(fd, 8) == 0;
    umask(old);
    if (ok && strcmp(bound, path) != 0) ok = symlink(bound, path) == 0;
    if (!ok)
    {
        close(fd);
        return -1;
    }
    return fd;
}

static NSArray<AVCaptureDevice *> *all_cameras(void)
{
    AVCaptureDeviceDiscoverySession *s = [AVCaptureDeviceDiscoverySession
        discoverySessionWithDeviceTypes:@[ AVCaptureDeviceTypeExternal ]
                              mediaType:AVMediaTypeVideo
                               position:AVCaptureDevicePositionUnspecified];
    return s.devices;
}

static void on_signal(int sig)
{
    (void)sig;
    stopping = 1;
}

int main(int argc, char **argv)
{
    @autoreleasepool
    {
        if (argc < 2)
        {
            fprintf(stderr, "Usage: kinect_colord OUTDIR [--fps 30|15|5] | kinect_colord --list\n");
            return 1;
        }
        if (!strcmp(argv[1], "--list"))
        {
            /* lists names and model IDs only; opens nothing */
            for (AVCaptureDevice *d in all_cameras())
                printf("%s%s | %s\n", [d.modelID isEqualToString:KINECT_COLOR_MODEL] ? "* " : "  ",
                       d.localizedName.UTF8String, d.modelID.UTF8String);
            return 0;
        }
        snprintf(out_dir, sizeof(out_dir), "%s", argv[1]);
        int fps = 30;
        for (int i = 2; i < argc; i++)
        {
            if (!strcmp(argv[i], "--fps") && i + 1 < argc) fps = atoi(argv[++i]);
            else { fprintf(stderr, "Unknown argument %s\n", argv[i]); return 1; }
        }
        if (fps != 5 && fps != 15) fps = 30;

        AVCaptureDevice *dev = nil;
        for (AVCaptureDevice *d in all_cameras())
            if ([d.modelID isEqualToString:KINECT_COLOR_MODEL]) { dev = d; break; }
        if (!dev)
        {
            fprintf(stderr, "Azure Kinect colour camera (045e:097d) not found; no other camera is used\n");
            return 3;
        }

        AVAuthorizationStatus auth = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
        if (auth == AVAuthorizationStatusNotDetermined)
        {
            __block int granted = -1;
            [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo
                                     completionHandler:^(BOOL g) { granted = g ? 1 : 0; }];
            for (int i = 0; i < 600 && granted < 0; i++)
                [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.1]];
            auth = granted == 1 ? AVAuthorizationStatusAuthorized : AVAuthorizationStatusDenied;
        }
        if (auth != AVAuthorizationStatusAuthorized)
        {
            fprintf(stderr, "No camera permission for this process. Start it from a terminal app that has Camera "
                            "access (System Settings > Privacy & Security > Camera); SSH sessions get none.\n");
            return 10;
        }

        AVCaptureDeviceFormat *format = nil;
        AVFrameRateRange *rate = nil;
        for (AVCaptureDeviceFormat *f in dev.formats)
        {
            CMVideoDimensions dim = CMVideoFormatDescriptionGetDimensions(f.formatDescription);
            if (dim.width != CW || dim.height != CH) continue;
            for (AVFrameRateRange *r in f.videoSupportedFrameRateRanges)
                if (fabs(r.maxFrameRate - fps) < 0.5) { format = f; rate = r; }
            if (format && CMFormatDescriptionGetMediaSubType(f.formatDescription) == '420v') break;
        }
        if (!format)
        {
            fprintf(stderr, "The colour camera offers no 1280x720 mode at %d fps\n", fps);
            return 4;
        }

        NSError *err = nil;
        AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:dev error:&err];
        if (!input)
        {
            fprintf(stderr, "Cannot open the colour camera: %s\n", err.localizedDescription.UTF8String);
            return 5;
        }
        published = calloc(1, RECORD_BYTES);
        if (!published) return 2;
        AVCaptureSession *session = [AVCaptureSession new];
        [session beginConfiguration];
        if (![session canAddInput:input]) return 5;
        [session addInput:input];
        AVCaptureVideoDataOutput *output = [AVCaptureVideoDataOutput new];
        output.videoSettings = @{
            (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange),
            (id)kCVPixelBufferWidthKey : @(CW),
            (id)kCVPixelBufferHeightKey : @(CH)
        };
        output.alwaysDiscardsLateVideoFrames = YES;
        Grabber *grabber = [Grabber new];
        [output setSampleBufferDelegate:grabber queue:dispatch_queue_create("kinect_colord", DISPATCH_QUEUE_SERIAL)];
        if (![session canAddOutput:output]) return 5;
        [session addOutput:output];
        if ([dev lockForConfiguration:&err])
        {
            dev.activeFormat = format;
            dev.activeVideoMinFrameDuration = rate.minFrameDuration;
            dev.activeVideoMaxFrameDuration = rate.minFrameDuration;
            [dev unlockForConfiguration];
        }
        [session commitConfiguration];

        signal(SIGINT, on_signal);
        signal(SIGTERM, on_signal);
        signal(SIGPIPE, SIG_IGN);
        char sock_path[2048] = "", sock_bound[2048] = "";
        pthread_t server;
        listen_fd = bind_socket(out_dir, "kinect_color.sock", sock_path, sizeof(sock_path), sock_bound, sizeof(sock_bound));
        if (listen_fd < 0 || pthread_create(&server, NULL, server_thread, NULL) != 0)
        {
            fprintf(stderr, "Cannot open %s/kinect_color.sock\n", out_dir);
            return 9;
        }
        [session startRunning];
        fprintf(stderr, "Streaming the Azure Kinect colour camera (%s), 1280x720 NV12 at %d fps\n",
                dev.uniqueID.UTF8String, fps);

        int exit_code = 0;
        uint64_t last_frames = 0, last_change = host_ns(mach_absolute_time());
        uint64_t win_start = last_change;
        while (!stopping)
        {
            [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:1.0]];
            uint64_t now = host_ns(mach_absolute_time());
            pthread_mutex_lock(&pub_lock);
            uint64_t frames = grabber->frames, win = grabber->win_frames;
            grabber->win_frames = 0;
            pthread_mutex_unlock(&pub_lock);
            double wall = (double)(now - win_start) / 1e9;
            win_start = now;
            char status[512];
            int n = snprintf(status, sizeof(status),
                             "{\"pid\": %d, \"unix_time\": %.3f, \"frames\": %llu, \"fps\": %.2f, \"bad_frames\": %llu,"
                             " \"width\": %d, \"height\": %d, \"socket\": \"%s\"}\n",
                             (int)getpid(), (double)unix_ns() / 1e9, (unsigned long long)frames, win / wall,
                             (unsigned long long)grabber->bad, CW, CH, sock_path);
            write_file("color_status.json", status, (size_t)n);
            if (frames != last_frames) { last_frames = frames; last_change = now; }
            else if (now - last_change > 10000000000ULL)
            {
                fprintf(stderr, "No colour frame for 10 seconds%s\n",
                        frames ? "" : " (no camera permission? see the header of kinect_colord.m)");
                exit_code = 6;
                break;
            }
        }
        stopping = 1;
        [session stopRunning];
        pthread_mutex_lock(&pub_lock);
        pthread_cond_broadcast(&pub_cond);
        pthread_mutex_unlock(&pub_lock);
        pthread_join(server, NULL);
        close(listen_fd);
        unlink(sock_path);
        if (strcmp(sock_bound, sock_path) != 0) unlink(sock_bound);
        fprintf(stderr, "Stopped, colour camera released (exit %d)\n", exit_code);
        return exit_code;
    }
}
