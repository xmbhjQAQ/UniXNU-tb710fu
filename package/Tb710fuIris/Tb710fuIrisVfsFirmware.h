// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "QcomMdt.h"
#include "Tb710fuIrisInputs.h"
#ifdef __cplusplus
extern "C" {
#endif
struct Tb710fuIrisVfsFirmware {
    QcomMdtImage image;
    uint64_t offsets[QCOM_MDT_MAX_SEGMENTS];
    uint8_t *file, *metadata;
    uint64_t metadata_bytes;
    unsigned loads;
};
int tb710fu_iris_prepare_addon_firmware(void);
int tb710fu_iris_has_addon_firmware(void);
int tb710fu_iris_read_vfs_firmware(struct Tb710fuIrisVfsFirmware *);
void tb710fu_iris_release_vfs_firmware(struct Tb710fuIrisVfsFirmware *);
#ifdef __cplusplus
}
#endif
