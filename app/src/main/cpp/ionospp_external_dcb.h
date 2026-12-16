#ifndef IONOSPP_EXTERNAL_DCB_H
#define IONOSPP_EXTERNAL_DCB_H

#define EXTERNAL_DCB_DISABLED 0
#define EXTERNAL_DCB_SELECTED_ONLY 1
#define EXTERNAL_DCB_AUTO 2

static inline int ionospp_precise_roti_dcb_mode_supported(int mode)
{
    return mode == EXTERNAL_DCB_DISABLED || mode == EXTERNAL_DCB_SELECTED_ONLY;
}

#endif
