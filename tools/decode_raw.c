/* decode_raw: decode saved NFOV raw frames to depth+IR records (same 72-byte
 * header layout as kinect_depthd, sensor fields from the frame footer).
 * Honors OPENK4A_DEPTH_TABLES. --cpu uses the pure CPU path.
 * Local addition to mac-kinect. Usage: decode_raw [--cpu] OUT.rec RAW...  */
#include "accelerated.h"
int main(int argc,char **argv) {
    int a=1; bool cpu=false;
    if(a<argc && !strcmp(argv[a],"--cpu")) { cpu=true; a++; }
    if(argc-a<2) { fprintf(stderr,"Usage: decode_raw [--cpu] OUT.rec RAW...\n"); return 1; }
    char source[512];
    openk4a_depth_model_t *m=openk4a_depth_model_open(K4A_DEPTH_MODE_NFOV_UNBINNED,NULL,0,NULL,source,sizeof(source));
    accelerated_depth *d=accelerated_depth_create(!cpu);
    if(!m||!d) return 2;
    fprintf(stderr,"tables: %s, backend %s\n",source,accelerated_depth_uses_metal(d)?"metal":"cpu");
    FILE *out=fopen(argv[a],"wb"); if(!out) { perror(argv[a]); return 2; }
    uint8_t *raw=malloc(5310760); uint16_t *depth=malloc(640*576*2),*ir=malloc(640*576*2);
    uint8_t hdr[72];
    for(int i=a+1;i<argc;i++) {
        FILE *f=fopen(argv[i],"rb"); if(!f) { perror(argv[i]); return 3; }
        bool ok=fread(raw,1,5310760,f)==5310760; fclose(f); if(!ok) return 3;
        openk4a_depth_times_t t; accelerated_depth_decode_ir(d,m,raw,5310760,depth,ir,&t);
        openk4a_frame_info_t info={0}; openk4a_frame_info(raw,5310760,&info);
        uint64_t u[6]={0x3152495044344b4bULL,(uint64_t)(i-a),0,0,info.exposure_ticks,t.total_nsec};
        uint32_t wh[2]={640,576}; float tf[3]={info.sensor_temp_c,info.laser_temp_c[0],info.laser_temp_c[1]};
        uint32_t flags=accelerated_depth_uses_metal(d)?1u:0u;
        memcpy(hdr,u,48); memcpy(hdr+48,wh,8); memcpy(hdr+56,tf,12); memcpy(hdr+68,&flags,4);
        fwrite(hdr,72,1,out); fwrite(depth,2,640*576,out); fwrite(ir,2,640*576,out);
    }
    fclose(out); free(raw); free(depth); free(ir);
    accelerated_depth_destroy(d); openk4a_depth_model_free(m);
    return 0;
}
