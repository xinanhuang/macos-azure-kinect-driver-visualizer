/* ---- armlab local additions (appended to mac-kinect accelerated.c) ----
 * (the marker text above is what apply_local_patch.sh looks for)
 * Same Metal-hybrid pass as accelerated_depth_decode, but also fills the
 * nine-tap IR (active-brightness) plane, and an exporter that writes the
 * loaded depth model in OpenK4A's own table-file format (OK4ADPTH). */
bool accelerated_depth_decode_ir(accelerated_depth *d,openk4a_depth_model_t *m,const uint8_t *raw,size_t size,
                                 uint16_t *depth,uint16_t *ir,openk4a_depth_times_t *times) {
    if(!d || !openk4a_depth_model_valid(m) || !raw || !depth || size!=5310760) return false;
    if(!d->filter || m->width!=640 || m->height!=576 || m->mode!=K4A_DEPTH_MODE_NFOV_UNBINNED) {
        openk4a_depth_decode_full(m,raw,size,depth,ir,times); return true;
    }
    uint64_t start=openk4a_now_fine_nsec();
    depth_track_temperature(m,raw,size);
    openk4a_layout_t layout=depth_layout(m);
    if(ir) memset(m->ir_amp,0,m->pixels*sizeof(float));
    depth_unpack(m,raw,size,&layout);
    depth_project(m,ir);
    uint64_t filter_start=openk4a_now_fine_nsec();
    const float *values=NULL;
    if(metal_filter_run(d->filter,m->proj,m->weight_table,m->weight_scale,m->center_low_ab_threshold,&values)) {
        for(size_t i=0;i<m->pixels;i++) {
            float phase[3],amplitude[3];
            for(size_t f=0;f<3;f++) { phase[f]=values[f*2*m->pixels+i]; amplitude[f]=values[(f*2+1)*m->pixels+i]; }
            depth_conclude(m,i,phase,amplitude,depth);
        }
    } else {
        fprintf(stderr,"Falling back to CPU filtering\n");
        metal_filter_destroy(d->filter); d->filter=NULL;
        depth_filter(m,depth);
    }
    uint64_t end=openk4a_now_fine_nsec();
    if(times) { times->projection_nsec=filter_start-start;times->filter_nsec=end-filter_start;times->total_nsec=end-start; }
    return true;
}

/* Writes the model as an OK4ADPTH table file (the layout model_from_file reads).
 * radial_to_z_override: NULL keeps the model's table; flags_override < 0 keeps flags. */
bool accelerated_depth_export_tables(const openk4a_depth_model_t *m,const char *path,
                                     const uint16_t *radial_to_z_override,int flags_override) {
    if(!openk4a_depth_model_valid(m) || !path) return false;
    openk4a_table_header_t h; memset(&h,0,sizeof(h));
    h.mode=(uint32_t)m->mode; h.width=(uint32_t)m->width; h.height=(uint32_t)m->height;
    h.flags=flags_override<0?m->flags:(uint32_t)flags_override;
    const float s[24]={m->spatial_temp_factor,m->p0_phase_conversion,m->inv_2pi,m->two_pi,m->output_scale,
        m->ab_multiplier,m->ab_min_freq_threshold,m->ab_sum_threshold,m->ab_ratio_threshold,m->max_conf_sq,
        m->saturated_input,m->saturated_ab,m->reflectivity_min_threshold,m->radial_min,m->radial_max,
        m->invalid_lut_entry,m->jbl_exp_term,m->jbl_edge_threshold,m->center_low_ab_threshold,
        m->neighbor_low_ab_threshold,m->r_offset[0],m->r_offset[1],m->r_scale[0],m->r_scale[1]};
    memcpy(h.scalars,s,sizeof(s));
    memcpy(h.alpha,m->alpha,sizeof(h.alpha)); memcpy(h.c_m,m->c_m,sizeof(h.c_m));
    memcpy(h.c_md,m->c_md,sizeof(h.c_md)); memcpy(h.c_t,m->t,sizeof(h.c_t));
    memcpy(h.row_coeffs,m->row_coeffs,sizeof(h.row_coeffs));
    memcpy(h.inverse_r,m->inverse_r,sizeof(h.inverse_r)); memcpy(h.inverse_i,m->inverse_i,sizeof(h.inverse_i));
    FILE *f=fopen(path,"wb"); if(!f) return false;
    bool ok=fwrite(OPENK4A_DEPTH_TABLES_MAGIC,1,8,f)==8 && fwrite(&h,sizeof(h),1,f)==1 &&
            fwrite(m->col_coeffs,sizeof(float),(size_t)m->height*3,f)==(size_t)m->height*3 &&
            fwrite(m->lut,sizeof(float),OPENK4A_DEALIAS_ENTRIES*3,f)==OPENK4A_DEALIAS_ENTRIES*3;
    uint16_t *phase=malloc(m->pixels*sizeof(uint16_t));
    if(!phase) ok=false;
    for(int fq=0;ok && fq<3;fq++) {
        const float *theta=m->theta+(size_t)fq*m->pixels;
        for(size_t i=0;i<m->pixels;i++) {
            double turns=(double)theta[i]/(double)m->p0_phase_conversion;
            turns-=floor(turns);
            long v=lround(turns*65535.0); if(v>65535) v=0;
            phase[i]=(uint16_t)v;
        }
        ok=fwrite(phase,sizeof(uint16_t),m->pixels,f)==m->pixels;
    }
    free(phase);
    const uint16_t *rz=radial_to_z_override?radial_to_z_override:m->radial_to_z;
    if(ok) ok=fwrite(rz,sizeof(uint16_t),m->pixels,f)==m->pixels;
    if(fclose(f)!=0) ok=false;
    return ok;
}
