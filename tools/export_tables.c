/* export_tables: write the depth model OpenK4A would load (builtin unless
 * OPENK4A_DEPTH_TABLES is set) in OpenK4A's OK4ADPTH table-file format.
 * Local addition to mac-kinect. Usage: export_tables OUT.bin */
#include "accelerated.h"
int main(int argc,char **argv) {
    if(argc!=2) { fprintf(stderr,"Usage: export_tables OUT.bin\n"); return 1; }
    char source[512];
    openk4a_depth_model_t *m=openk4a_depth_model_open(K4A_DEPTH_MODE_NFOV_UNBINNED,NULL,0,NULL,source,sizeof(source));
    if(!m) return 2;
    bool ok=accelerated_depth_export_tables(m,argv[1],NULL,-1);
    fprintf(stderr,"model from %s -> %s: %s\n",source,argv[1],ok?"ok":"FAILED");
    openk4a_depth_model_free(m);
    return ok?0:3;
}
