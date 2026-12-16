/* kinect_depthd: Azure Kinect NFOV_UNBINNED depth + IR over libusb, decoded with
 * mac-kinect's OpenK4A CPU/Metal pipeline, served on a Unix-domain socket.
 *
 * Local addition to mac-kinect (not upstream). No TCP/IP listener: the only
 * endpoint is OUTDIR/kinect.sock (owner only), so nothing is reachable from any
 * network interface. Opens only the Kinect depth MCU (045e:097c); never touches
 * the colour camera or any other USB/UVC device.
 *
 * Usage: kinect_depthd OUTDIR [--fps 30|15|5] [--cpu] [--frames N]
 *                             [--record N FILE] [--save-raw N] [--no-socket]
 *
 * Files written in OUTDIR:
 *   camera-calibration.json  the device's factory calibration (as read)
 *   intrinsics.json          depth intrinsics/extrinsics parsed by the SDK
 *   rays.bin                 float32 [576][640][2]: x/z, y/z per pixel (NaN = no ray)
 *   tof-calibration.bin      the depth engine's ToF calibration block (NV IR sensor cal)
 *   status.json              live stats, rewritten about once a second
 *   kinect.sock              frame endpoint (see protocol below)
 *
 * Frame record (socket reply and --record file entries), little endian:
 *   u64 magic 'K4ADPIR1' (0x3152495044344b4b... see FRAME_MAGIC)
 *   u64 sequence (decoded frame counter, starts at 1)
 *   u64 host_monotonic_ns at USB receipt
 *   u64 host_unix_ns at USB receipt (CLOCK_REALTIME)
 *   u64 sensor exposure ticks (90 kHz device clock, from the frame footer)
 *   u64 decode_ns
 *   u32 width (640), u32 height (576)
 *   f32 sensor_temp_c, f32 laser_temp_c[2], u32 flags (bit0 = Metal used)
 *   then u16 depth_mm[576][640] (0 = invalid), u16 ir[576][640]
 *   Header is 72 bytes.
 *
 * Socket protocol (several clients at once, up to 8): client sends 9 bytes: 'F' + u64 min_sequence. The server
 * replies with the newest frame once its sequence >= min_sequence, or after
 * 2 s with whatever it has (the client checks the sequence). 'C' returns
 * intrinsics.json (u32 length + bytes).
 */
#include "portable.h"
#include "accelerated.h"
#include <k4ainternal/depth_mcu.h>
#include <k4ainternal/image.h>
#include <k4ainternal/allocator.h>
#include <signal.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>
#include <math.h>
#include <errno.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/resource.h>

#define RAW_SIZE 5310760
#define W 640
#define H 576
#define PIXELS (W * H)
#define FRAME_MAGIC 0x3152495044344b4bULL /* "KK4DPIR1" little endian */
#define HEADER_BYTES 72
#define RECORD_BYTES (HEADER_BYTES + 2 * PIXELS * 2)

char K4A_ENV_VAR_LOG_TO_A_FILE[] = "K4A_ENABLE_LOG_TO_A_FILE";
static volatile sig_atomic_t stopping;
static void stop(int sig) { (void)sig; stopping = 1; }

/* raw hand-off from the USB callback */
static pthread_mutex_t raw_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t raw_ready = PTHREAD_COND_INITIALIZER;
static uint8_t pending[RAW_SIZE];
static bool have_raw;
static unsigned long usb_received, usb_replaced;
static uint64_t receipt_mono, receipt_unix;

/* latest decoded frame, published for the socket thread */
static pthread_mutex_t pub_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pub_cond = PTHREAD_COND_INITIALIZER;
static uint8_t published[RECORD_BYTES];
static uint64_t published_seq;

static char intrinsics_json[8192];
static size_t intrinsics_len;

static uint64_t unix_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static double cpu_seconds(void)
{
    struct rusage u;
    getrusage(RUSAGE_SELF, &u);
    return (double)u.ru_utime.tv_sec + u.ru_utime.tv_usec / 1e6 + (double)u.ru_stime.tv_sec + u.ru_stime.tv_usec / 1e6;
}

static bool write_file(const char *dir, const char *name, const void *data, size_t size)
{
    char path[4096], tmp[4096];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    snprintf(tmp, sizeof(tmp), "%s/%s.tmp", dir, name);
    FILE *f = fopen(tmp, "wb");
    if (!f) return false;
    bool ok = fwrite(data, 1, size, f) == size;
    if (fclose(f) != 0) ok = false;
    return ok && rename(tmp, path) == 0;
}

static void on_frame(k4a_result_t result, k4a_image_t image, void *context)
{
    (void)context;
    if (result != K4A_RESULT_SUCCEEDED || !image || image_get_size(image) != RAW_SIZE) return;
    pthread_mutex_lock(&raw_lock);
    if (have_raw) usb_replaced++;
    memcpy(pending, image_get_buffer(image), RAW_SIZE);
    receipt_mono = openk4a_now_fine_nsec();
    receipt_unix = unix_ns();
    usb_received++;
    have_raw = true;
    pthread_cond_signal(&raw_ready);
    pthread_mutex_unlock(&raw_lock);
}

static bool calibration_outputs(char *json, size_t size, const char *dir);

static bool load_calibration(depthmcu_t device, const char *dir)
{
    char *json = calloc(1, 2000000);
    size_t size = 0;
    if (!json) return false;
    bool ok = depthmcu_get_extrinsic_calibration(device, json, 1999999, &size) == K4A_RESULT_SUCCEEDED;
    if (ok)
    {
        while (size > 0 && json[size - 1] == '\0') size--;
        write_file(dir, "camera-calibration.json", json, size);
        ok = calibration_outputs(json, size, dir);
    }
    free(json);
    return ok;
}

/* json must have at least one writable byte after size (NUL terminator). */
static bool calibration_outputs(char *json, size_t size, const char *dir)
{
    k4a_calibration_t cal;
    json[size] = '\0';
    if (k4a_calibration_get_from_raw(json, size + 1, K4A_DEPTH_MODE_NFOV_UNBINNED, K4A_COLOR_RESOLUTION_720P,
                                     &cal) != K4A_RESULT_SUCCEEDED)
        return false;

    const k4a_calibration_intrinsic_parameters_t *p = &cal.depth_camera_calibration.intrinsics.parameters;
    const k4a_calibration_extrinsics_t *e = &cal.extrinsics[K4A_CALIBRATION_TYPE_DEPTH][K4A_CALIBRATION_TYPE_COLOR];
    const k4a_calibration_intrinsic_parameters_t *c = &cal.color_camera_calibration.intrinsics.parameters;
    intrinsics_len = (size_t)snprintf(intrinsics_json, sizeof(intrinsics_json),
        "{\n  \"source\": \"device factory calibration via k4a_calibration_get_from_raw (NFOV_UNBINNED)\",\n"
        "  \"depth\": {\"width\": %d, \"height\": %d, \"model_type\": %d,\n"
        "    \"fx\": %.9g, \"fy\": %.9g, \"cx\": %.9g, \"cy\": %.9g,\n"
        "    \"k1\": %.9g, \"k2\": %.9g, \"k3\": %.9g, \"k4\": %.9g, \"k5\": %.9g, \"k6\": %.9g,\n"
        "    \"p1\": %.9g, \"p2\": %.9g, \"codx\": %.9g, \"cody\": %.9g, \"metric_radius\": %.9g},\n"
        "  \"color_720p\": {\"width\": %d, \"height\": %d, \"fx\": %.9g, \"fy\": %.9g, \"cx\": %.9g, \"cy\": %.9g,\n"
        "    \"k1\": %.9g, \"k2\": %.9g, \"k3\": %.9g, \"k4\": %.9g, \"k5\": %.9g, \"k6\": %.9g, \"p1\": %.9g, \"p2\": %.9g},\n"
        "  \"depth_to_color\": {\"rotation\": [%.9g, %.9g, %.9g, %.9g, %.9g, %.9g, %.9g, %.9g, %.9g],\n"
        "    \"translation_mm\": [%.9g, %.9g, %.9g]},\n"
        "  \"rays\": \"rays.bin: float32 [576][640][2] = (x/z, y/z) from k4a_calibration_2d_to_3d, NaN where invalid\"\n}\n",
        cal.depth_camera_calibration.resolution_width, cal.depth_camera_calibration.resolution_height,
        (int)cal.depth_camera_calibration.intrinsics.type, p->param.fx, p->param.fy, p->param.cx, p->param.cy,
        p->param.k1, p->param.k2, p->param.k3, p->param.k4, p->param.k5, p->param.k6, p->param.p1, p->param.p2,
        p->param.codx, p->param.cody, p->param.metric_radius,
        cal.color_camera_calibration.resolution_width, cal.color_camera_calibration.resolution_height,
        c->param.fx, c->param.fy, c->param.cx, c->param.cy, c->param.k1, c->param.k2, c->param.k3, c->param.k4,
        c->param.k5, c->param.k6, c->param.p1, c->param.p2,
        e->rotation[0], e->rotation[1], e->rotation[2], e->rotation[3], e->rotation[4], e->rotation[5],
        e->rotation[6], e->rotation[7], e->rotation[8], e->translation[0], e->translation[1], e->translation[2]);
    write_file(dir, "intrinsics.json", intrinsics_json, intrinsics_len);

    float *rays = malloc(PIXELS * 2 * sizeof(float));
    if (!rays) return false;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
        {
            k4a_float2_t px = {{(float)x, (float)y}};
            k4a_float3_t ray = {{0, 0, 0}};
            int valid = 0;
            size_t i = (size_t)y * W + x;
            if (k4a_calibration_2d_to_3d(&cal, &px, 1.0f, K4A_CALIBRATION_TYPE_DEPTH, K4A_CALIBRATION_TYPE_DEPTH,
                                         &ray, &valid) == K4A_RESULT_SUCCEEDED && valid && ray.xyz.z > 0)
            {
                rays[i * 2] = ray.xyz.x / ray.xyz.z;
                rays[i * 2 + 1] = ray.xyz.y / ray.xyz.z;
            }
            else
            {
                rays[i * 2] = NAN;
                rays[i * 2 + 1] = NAN;
            }
        }
    bool wrote = write_file(dir, "rays.bin", rays, PIXELS * 2 * sizeof(float));
    free(rays);
    return wrote;
}

/* ---- socket server ---- */
static int listen_fd = -1;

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

static void serve_client(int fd, uint8_t *copy)
{
    struct timeval tv = {2, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
    for (;;)
    {
        uint8_t cmd;
        if (stopping || !recv_all(fd, &cmd, 1)) return;
        if (cmd == 'C')
        {
            uint32_t len = (uint32_t)intrinsics_len;
            if (!send_all(fd, &len, 4) || !send_all(fd, intrinsics_json, len)) return;
            continue;
        }
        if (cmd != 'F') return;
        uint64_t min_seq;
        if (!recv_all(fd, &min_seq, 8)) return;
        pthread_mutex_lock(&pub_lock);
        struct timespec deadline;
        clock_gettime(CLOCK_REALTIME, &deadline);
        deadline.tv_sec += 2;
        while (!stopping && published_seq < min_seq)
            if (pthread_cond_timedwait(&pub_cond, &pub_lock, &deadline) == ETIMEDOUT) break;
        bool have = published_seq > 0;
        if (have) memcpy(copy, published, RECORD_BYTES);
        pthread_mutex_unlock(&pub_lock);
        if (!have)
        {
            uint64_t zero = 0; /* magic 0 = no frame yet */
            if (!send_all(fd, &zero, 8)) return;
            continue;
        }
        if (!send_all(fd, copy, RECORD_BYTES)) return;
    }
}

/* One thread per client (at most MAX_CLIENTS), so a long-lived reader such as
 * the viewer never blocks another client. Each thread keeps its own copy buffer. */
#define MAX_CLIENTS 8
static pthread_mutex_t clients_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t clients_done = PTHREAD_COND_INITIALIZER;
static int clients;

static void *client_thread(void *arg)
{
    int fd = (int)(intptr_t)arg;
    uint8_t *copy = malloc(RECORD_BYTES);
    if (copy) serve_client(fd, copy);
    free(copy);
    close(fd);
    pthread_mutex_lock(&clients_lock);
    clients--;
    pthread_cond_broadcast(&clients_done);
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
        if (!room || pthread_create(&t, NULL, client_thread, (void *)(intptr_t)fd) != 0)
        {
            if (room)
            {
                pthread_mutex_lock(&clients_lock);
                clients--;
                pthread_mutex_unlock(&clients_lock);
            }
            close(fd); /* too many clients: refuse */
            continue;
        }
        pthread_detach(t);
    }
    /* clients notice `stopping` within their 2 s socket timeouts */
    pthread_mutex_lock(&clients_lock);
    struct timespec deadline;
    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += 3;
    while (clients > 0)
        if (pthread_cond_timedwait(&clients_done, &clients_lock, &deadline) == ETIMEDOUT) break;
    pthread_mutex_unlock(&clients_lock);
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

static void put_u64(uint8_t *p, uint64_t v) { memcpy(p, &v, 8); }
static void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static void put_f32(uint8_t *p, float v) { memcpy(p, &v, 4); }

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        fprintf(stderr, "Usage: kinect_depthd OUTDIR [--fps 30|15|5] [--cpu] [--frames N] [--record N FILE] "
                        "[--save-raw N] [--no-socket]\n");
        return 1;
    }
    if (!strcmp(argv[1], "--calib-json"))
    {
        /* Offline: kinect_depthd --calib-json camera-calibration.json OUTDIR -> intrinsics.json, rays.bin */
        if (argc != 4) return 1;
        FILE *f = fopen(argv[2], "rb");
        if (!f) { perror(argv[2]); return 1; }
        char *json = calloc(1, 2000001);
        size_t n = json ? fread(json, 1, 2000000, f) : 0;
        fclose(f);
        while (n > 0 && json[n - 1] == '\0') n--;
        bool ok = n > 0 && calibration_outputs(json, n, argv[3]);
        free(json);
        fprintf(stderr, "%s\n", ok ? "wrote intrinsics.json and rays.bin" : "calibration parse failed");
        return ok ? 0 : 7;
    }
    const char *dir = argv[1];
    int fps = 30;
    bool use_cpu = false, use_socket = true;
    unsigned long max_frames = 0, record_n = 0, raw_n = 0;
    const char *record_path = NULL;
    for (int i = 2; i < argc; i++)
    {
        if (!strcmp(argv[i], "--fps") && i + 1 < argc) fps = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--cpu")) use_cpu = true;
        else if (!strcmp(argv[i], "--no-socket")) use_socket = false;
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) max_frames = strtoul(argv[++i], NULL, 10);
        else if (!strcmp(argv[i], "--save-raw") && i + 1 < argc) raw_n = strtoul(argv[++i], NULL, 10);
        else if (!strcmp(argv[i], "--record") && i + 2 < argc)
        {
            record_n = strtoul(argv[++i], NULL, 10);
            record_path = argv[++i];
        }
        else { fprintf(stderr, "Unknown argument %s\n", argv[i]); return 1; }
    }
    k4a_fps_t k4a_fps = fps == 5 ? K4A_FRAMES_PER_SECOND_5 : fps == 15 ? K4A_FRAMES_PER_SECOND_15 : K4A_FRAMES_PER_SECOND_30;
    if (fps != 5 && fps != 15) fps = 30;

    char source[512];
    openk4a_depth_model_t *model =
        openk4a_depth_model_open(K4A_DEPTH_MODE_NFOV_UNBINNED, NULL, 0, NULL, source, sizeof(source));
    if (!model) return 2;
    accelerated_depth *decoder = accelerated_depth_create(!use_cpu);
    if (!decoder) return 2;
    fprintf(stderr, "Depth backend: %s; ToF tables: %s\n",
            accelerated_depth_uses_metal(decoder) ? "Metal filter + CPU" : "CPU", source);

    uint8_t *raw = malloc(RAW_SIZE);
    uint16_t *depth = malloc(PIXELS * 2), *ir = malloc(PIXELS * 2);
    uint8_t *record = malloc(RECORD_BYTES);
    FILE *record_file = NULL;
    if (!raw || !depth || !ir || !record) return 2;
    if (record_n)
    {
        record_file = fopen(record_path, "wb");
        if (!record_file) { perror(record_path); return 2; }
    }
    char rawdir[4096];
    if (raw_n)
    {
        snprintf(rawdir, sizeof(rawdir), "%s/raw", dir);
        mkdir(rawdir, 0755);
    }

    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGPIPE, SIG_IGN);
    allocator_initialize();
    depthmcu_t device = NULL;
    int exit_code = 0;
    bool streaming = false;
    pthread_t server;
    bool server_started = false;
    char sock_path[4096] = "", sock_bound[4096] = "";

    if (depthmcu_create(0, &device) != K4A_RESULT_SUCCEEDED || !depthmcu_wait_is_ready(device))
    {
        fprintf(stderr, "Cannot open the Kinect depth MCU (045e:097c)\n");
        exit_code = 3;
        goto cleanup;
    }
    depthmcu_depth_stop_streaming(device, true);
    if (!load_calibration(device, dir))
    {
        fprintf(stderr, "Camera calibration failed\n");
        exit_code = 7;
        goto cleanup;
    }
    streaming = true; /* from here on, stop streaming on exit */
    if (depthmcu_depth_set_capture_mode(device, K4A_DEPTH_MODE_NFOV_UNBINNED) != K4A_RESULT_SUCCEEDED)
    {
        exit_code = 4;
        goto cleanup;
    }
    {
        uint8_t *block = malloc(2000000);
        size_t got = 0;
        if (block && depthmcu_get_cal(device, block, 2000000, &got) == K4A_RESULT_SUCCEEDED)
        {
            write_file(dir, "tof-calibration.bin", block, got);
            fprintf(stderr, "ToF calibration block: %zu bytes saved (python/make_unit_tables.py turns it into tables)\n", got);
        }
        else fprintf(stderr, "ToF calibration block read failed\n");
        free(block);
    }
    if (depthmcu_depth_set_fps(device, k4a_fps) != K4A_RESULT_SUCCEEDED ||
        depthmcu_depth_start_streaming(device, on_frame, NULL) != K4A_RESULT_SUCCEEDED)
    {
        exit_code = 4;
        goto cleanup;
    }
    if (use_socket)
    {
        listen_fd = bind_socket(dir, "kinect.sock", sock_path, sizeof(sock_path), sock_bound, sizeof(sock_bound));
        if (listen_fd < 0 ||
            pthread_create(&server, NULL, server_thread, NULL) != 0)
        {
            fprintf(stderr, "Cannot open %s/kinect.sock\n", dir);
            exit_code = 9;
            goto cleanup;
        }
        server_started = true;
    }
    fprintf(stderr, "Streaming NFOV_UNBINNED at %d fps\n", fps);

    unsigned long decoded = 0, recorded = 0, raw_saved = 0;
    uint64_t last_frame = openk4a_now_fine_nsec(), last_ticks = 0;
    /* per-status-window stats */
    uint64_t win_start = openk4a_now_fine_nsec();
    double win_cpu = cpu_seconds();
    unsigned long win_frames = 0, win_bad_ticks = 0;
    double win_decode_ms = 0, win_decode_max = 0, win_tick_ms = 0;
    unsigned long win_tick_n = 0;
    double total_decode_ms = 0;
    float temp_c = 0, laser_c[2] = {0, 0};
    while (!stopping)
    {
        pthread_mutex_lock(&raw_lock);
        if (!have_raw)
        {
            struct timespec deadline;
            clock_gettime(CLOCK_REALTIME, &deadline);
            deadline.tv_sec++;
            pthread_cond_timedwait(&raw_ready, &raw_lock, &deadline);
        }
        if (!have_raw)
        {
            pthread_mutex_unlock(&raw_lock);
            if (openk4a_now_fine_nsec() - last_frame > 10000000000ULL)
            {
                fprintf(stderr, "No raw frame for 10 seconds\n");
                exit_code = 5;
                break;
            }
            continue;
        }
        memcpy(raw, pending, RAW_SIZE);
        uint64_t mono = receipt_mono, unixt = receipt_unix;
        unsigned long received = usb_received, replaced = usb_replaced;
        have_raw = false;
        pthread_mutex_unlock(&raw_lock);
        last_frame = openk4a_now_fine_nsec();

        openk4a_depth_times_t timing;
        if (!accelerated_depth_decode_ir(decoder, model, raw, RAW_SIZE, depth, ir, &timing))
        {
            exit_code = 8;
            break;
        }
        openk4a_frame_info_t info = {0};
        openk4a_frame_info(raw, RAW_SIZE, &info);
        decoded++;
        temp_c = info.sensor_temp_c;
        laser_c[0] = info.laser_temp_c[0];
        laser_c[1] = info.laser_temp_c[1];

        put_u64(record, FRAME_MAGIC);
        put_u64(record + 8, decoded);
        put_u64(record + 16, mono);
        put_u64(record + 24, unixt);
        put_u64(record + 32, info.exposure_ticks);
        put_u64(record + 40, timing.total_nsec);
        put_u32(record + 48, W);
        put_u32(record + 52, H);
        put_f32(record + 56, info.sensor_temp_c);
        put_f32(record + 60, info.laser_temp_c[0]);
        put_f32(record + 64, info.laser_temp_c[1]);
        put_u32(record + 68, accelerated_depth_uses_metal(decoder) ? 1u : 0u);
        memcpy(record + HEADER_BYTES, depth, PIXELS * 2);
        memcpy(record + HEADER_BYTES + PIXELS * 2, ir, PIXELS * 2);

        pthread_mutex_lock(&pub_lock);
        memcpy(published, record, RECORD_BYTES);
        published_seq = decoded;
        pthread_cond_broadcast(&pub_cond);
        pthread_mutex_unlock(&pub_lock);

        if (record_file && recorded < record_n)
        {
            if (fwrite(record, RECORD_BYTES, 1, record_file) != 1) { exit_code = 6; break; }
            if (++recorded == record_n) { fclose(record_file); record_file = NULL; fprintf(stderr, "Recorded %lu frames\n", recorded); }
        }
        if (raw_saved < raw_n)
        {
            char name[64];
            snprintf(name, sizeof(name), "raw/raw_%06lu.bin", decoded);
            write_file(dir, name, raw, RAW_SIZE);
            raw_saved++;
        }

        double dms = (double)timing.total_nsec / 1e6;
        total_decode_ms += dms;
        win_frames++;
        win_decode_ms += dms;
        if (dms > win_decode_max) win_decode_max = dms;
        if (last_ticks && info.exposure_ticks > last_ticks)
        {
            double ms = (double)(info.exposure_ticks - last_ticks) / 90.0;
            win_tick_ms += ms;
            win_tick_n++;
        }
        else if (last_ticks) win_bad_ticks++;
        last_ticks = info.exposure_ticks;

        uint64_t now = openk4a_now_fine_nsec();
        if (now - win_start >= 1000000000ULL)
        {
            double wall = (double)(now - win_start) / 1e9, cpu = cpu_seconds();
            char status[1024];
            int n = snprintf(status, sizeof(status),
                "{\"pid\": %d, \"unix_time\": %.3f, \"decoded\": %lu, \"usb_received\": %lu, \"usb_replaced\": %lu,\n"
                " \"fps\": %.2f, \"decode_ms_mean\": %.2f, \"decode_ms_max\": %.2f, \"decode_ms_mean_total\": %.2f,\n"
                " \"sensor_dt_ms_mean\": %.3f, \"sensor_ticks_not_advancing\": %lu, \"cpu_percent\": %.1f,\n"
                " \"sensor_temp_c\": %.2f, \"laser_temp_c\": [%.2f, %.2f], \"backend\": \"%s\", \"tables\": \"%s\",\n"
                " \"socket\": \"%s\"}\n",
                (int)getpid(), (double)unix_ns() / 1e9, decoded, received, replaced, win_frames / wall,
                win_decode_ms / win_frames, win_decode_max, total_decode_ms / decoded,
                win_tick_n ? win_tick_ms / win_tick_n : 0.0, win_bad_ticks, 100.0 * (cpu - win_cpu) / wall,
                temp_c, laser_c[0], laser_c[1], accelerated_depth_uses_metal(decoder) ? "metal" : "cpu", source,
                sock_path);
            write_file(dir, "status.json", status, (size_t)n);
            fprintf(stderr, "fps=%.2f decode=%.1f/%.1f ms dt=%.2f ms cpu=%.0f%% T=%.1fC decoded=%lu usb=%lu replaced=%lu\n",
                    win_frames / wall, win_decode_ms / win_frames, win_decode_max,
                    win_tick_n ? win_tick_ms / win_tick_n : 0.0, 100.0 * (cpu - win_cpu) / wall, temp_c, decoded,
                    received, replaced);
            win_start = now;
            win_cpu = cpu;
            win_frames = win_tick_n = win_bad_ticks = 0;
            win_decode_ms = win_decode_max = win_tick_ms = 0;
        }
        if (max_frames && decoded >= max_frames) break;
    }
cleanup:
    stopping = 1;
    if (server_started)
    {
        pthread_mutex_lock(&pub_lock);
        pthread_cond_broadcast(&pub_cond);
        pthread_mutex_unlock(&pub_lock);
        pthread_join(server, NULL);
    }
    if (listen_fd >= 0) close(listen_fd);
    if (sock_path[0]) unlink(sock_path);
    if (sock_bound[0] && strcmp(sock_bound, sock_path) != 0) unlink(sock_bound);
    if (record_file) fclose(record_file);
    if (streaming) depthmcu_depth_stop_streaming(device, false);
    if (device) depthmcu_destroy(device);
    free(raw); free(depth); free(ir); free(record);
    accelerated_depth_destroy(decoder);
    openk4a_depth_model_free(model);
    fprintf(stderr, "Stopped, device released (exit %d)\n", exit_code);
    return exit_code;
}
