// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#define TB710FU_IRIS_VFS_PATH "/private/var/firmware/qcom/sm8650/xiaoxin/gt/vpu33_4v.mbn"
#ifndef TB710FU_IRIS_ADDON_PATH
#define TB710FU_IRIS_ADDON_PATH "EFI/UniXNU/firmware/Video/vpu33_4v.mbn"
#endif
#define TB710FU_IRIS_SHA256 { \
    0x8e, 0x15, 0x61, 0x0b, 0x19, 0xad, 0xf2, 0xcf, \
    0xd7, 0x19, 0x40, 0x32, 0xad, 0x8f, 0x64, 0x36, \
    0x6b, 0x1a, 0xf3, 0xae, 0x64, 0xc5, 0x14, 0xd3, \
    0x5a, 0x6d, 0x32, 0x1c, 0x04, 0x8b, 0xe5, 0xc6  \
}
#define TB710FU_IRIS_SHA256_ADDON { \
    0x55, 0xa6, 0x09, 0xc9, 0x82, 0xd0, 0xc9, 0xda, \
    0x20, 0x66, 0xad, 0x38, 0xe8, 0xbf, 0x85, 0x8e, \
    0xa4, 0x8e, 0xe8, 0x0d, 0x3c, 0x3f, 0x4a, 0x63, \
    0xbd, 0xb7, 0x76, 0x88, 0x3f, 0x2d, 0x9f, 0x7f  \
}

#define TB710FU_IRIS_FILE_BYTES    2339528u
#define TB710FU_IRIS_REGION_BASE   0x9bb00000u
#define TB710FU_IRIS_REGION_BYTES  0x00800000u
#define TB710FU_IRIS_VPU_BASE      0x0aa00000u
#define TB710FU_IRIS_VPU_BYTES     0x000f0000u
#define TB710FU_IRIS_COMMAND_SID   0x1940u
#define TB710FU_IRIS_PIXEL_SID     0x1947u
#define TB710FU_IRIS_COMMAND_IOVA  0x25800000u
#define TB710FU_IRIS_COMMAND_BYTES 0xba800000u
#define TB710FU_IRIS_PIXEL_IOVA    0x00100000u
#define TB710FU_IRIS_PIXEL_BYTES   0xdff00000u
#define TB710FU_IRIS_CP_BASE       0x01000000u
#define TB710FU_IRIS_CP_BYTES      0x24800000u

/* SM8650 apps_smmu context bank GIC INTIDs (32 + SPI from sm8650.dtsi). */
#define TB710FU_IRIS_CB_INTIDS { \
    129, 130, 131, 132, 133, 134, 135, 136, 137, 138, 139, 140, 141, 142, 143, 144, \
    145, 146, 147, 148, 149, 150, 213, 214, 215, 216, 217, 218, 219, 220, 221, 222, \
    223, 224, 347, 348, 349, 350, 351, 352, 353, 354, 355, 356, 357, 358, 359, 360, \
    361, 362, 363, 364, 365, 366, 367, 368, 369, 370, 371, 372, 373, 374, 375, 376, \
    377, 427, 428, 429, 430, 431, 432, 433, 434, 435, 436, 437, 438, 439, 440, 441, \
    450, 451, 444, 453, 738, 455, 456, 457, 721, 722, 723, 724, 725, 726, 727, 728  \
}
