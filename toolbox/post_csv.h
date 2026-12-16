#ifndef IONOSPP_POST_CSV_H
#define IONOSPP_POST_CSV_H

/* Keep the CSV columns used by the existing native regression adapter. */
static void quoted(FILE *f,const char *text)
{
    fputc('"',f);
    for(const char *p=text?text:"";*p;p++){
        if(*p=='"')fputc('"',f);
        fputc(*p=='\r'||*p=='\n'?' ':*p,f);
    }
    fputc('"',f);
}
static void write_post_csv(FILE *f, SppResult **rows, int epochs, int models)
{
    fputs("epoch_index,model_index,model_name,gps_week,gps_tow,status,attempted,failure_stage,failure_code,integrity_status,"
          "x_m,y_m,z_m,latitude_deg,longitude_deg,height_m,nsat,used_gps,used_glo,used_gal,used_bds,used_qzs,"
          "pdop,hdop,vdop,clock_bias_s,residual_dof,diag_nobs,diag_no_eph,diag_prange_fail,diag_ionocorr_fail,"
          "diag_nv,diag_nx,iflc_plan_valid,iflc_reject_missing_bias,error_message,used_satellites,ion_input_trace,gim_trace,diagnostics,bdsk_quality_flags,bdsk_diagnostics\n",f);
    for(int m=0;m<models;m++){
        if(!rows[m])continue;
        for(int e=0;e<epochs;e++){
            const SppResult *r=rows[m]+e;
            fprintf(f,"%d,%d,",e,m);quoted(f,r->model_name);
            fprintf(f,",%d,%.9f,%d,%d,%d,%d,%d,%.12f,%.12f,%.12f,%.12f,%.12f,%.9f,"
                      "%d,%d,%d,%d,%d,%d,%.9f,%.9f,%.9f,%.15g,%d,%d,%d,%d,%d,%d,%d,%d,%d,",
                r->gps_week,r->gps_tow,r->status,r->attempted,r->failure_stage,r->failure_code,r->integrity_status,
                r->x,r->y,r->z,r->lat,r->lon,r->height,r->nsat,r->used_gps,r->used_glo,r->used_gal,r->used_bds,r->used_qzs,
                r->pdop,r->hdop,r->vdop,r->clock_bias,r->residual_dof,r->diag_nobs,r->diag_no_eph,r->diag_prange_fail,
                r->diag_ionocorr_fail,r->diag_nv,r->diag_nx,r->iflc_plan_valid,r->iflc_reject_missing_bias);
            quoted(f,r->error_msg);fputc(',',f);quoted(f,r->used_satellites);fputc(',',f);
            quoted(f,r->ion_input_trace);fputc(',',f);quoted(f,r->gim_trace);fputc(',',f);quoted(f,r->diag_msg);
            fprintf(f,",%u,",r->bdsk_quality_flags);quoted(f,r->bdsk_diagnostics);fputc('\n',f);
        }
    }
}

#endif
