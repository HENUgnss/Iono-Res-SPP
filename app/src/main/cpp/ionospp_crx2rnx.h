#ifndef IONOSPP_CRX2RNX_H
#define IONOSPP_CRX2RNX_H

#ifdef __cplusplus
extern "C" {
#endif

int ionospp_crx2rnx_file(const char *input_path, const char *output_path,
                         int skip_strange_epochs);

#ifdef __cplusplus
}
#endif

#endif
