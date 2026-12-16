#include "ionospp_roti_qc.h"

int roti_qc_process(roti_qc_point_t *p, int n, int profile,
                    const volatile int *cancel)
{
    return roti_qc_detect_and_repair(p, n, profile, cancel);
}
