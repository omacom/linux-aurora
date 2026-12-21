#ifndef __NVFW_PMU_H__
#define __NVFW_PMU_H__

struct nv_pmu_args {
	u32 reserved;
	u32 freq_hz;
	u32 trace_size;
	u32 trace_dma_base;
	u16 trace_dma_base1;
	u8 trace_dma_offset;
	u32 trace_dma_idx;
	bool secure_mode;
	bool raise_priv_sec;
	struct {
		u32 dma_base;
		u16 dma_base1;
		u8 dma_offset;
		u16 fb_size;
		u8 dma_idx;
	} gc6_ctx;
	u8 pad;
};

struct nv_flcn_mem_desc_v0 {
	u32 addr_lo;
	u32 addr_hi;
	u32 params;
};

#define NV_FLCN_MEM_DESC_PARAMS_SIZE_MASK                               0x00ffffffU
#define NV_FLCN_MEM_DESC_PARAMS_DMA_IDX_SHIFT                           29

/*
 * GP102+ PMU RTOS command-line arguments passed at top of DMEM (48 bytes).
 * Matches the super-surface / FBQ boot ABI used by Pascal dGPU PMU RTOS.
 */
struct nv_pmu_args_gp102 {
	u32 cpu_freq_hz;
	struct nv_flcn_mem_desc_v0 trace_buf;
	struct nv_flcn_mem_desc_v0 gc6_ctx;
	struct nv_flcn_mem_desc_v0 super_surface;
#define NV_PMU_ARGS_GP102_FLAGS_FBQ                                     BIT(2)
	u32 flags;
	u32 ctx_bind_addr;
};

#define NV_PMU_UNIT_REWIND                                                 0x00
#define NV_PMU_UNIT_I2C                                                    0x01
#define NV_PMU_UNIT_CMDMGMT                                                0x01
#define NV_PMU_UNIT_INIT                                                   0x07
#define NV_PMU_UNIT_ACR                                                    0x0a
#define NV_PMU_UNIT_CLK                                                    0x0d
#define NV_PMU_UNIT_VOLT                                                   0x0e
#define NV_PMU_UNIT_INIT_DGPU                                              0x0f
#define NV_PMU_UNIT_FAN                                                    0x12
#define NV_PMU_UNIT_PERF                                                   0x13
#define NV_PMU_UNIT_THERM                                                  0x14
#define NV_PMU_UNIT_PMGR                                                   0x18

#define NV_PMU_DMAIDX_UCODE                                                0
#define NV_PMU_DMAIDX_VIRT                                                 1
#define NV_PMU_DMAIDX_PHYS_VID                                             2
#define NV_PMU_DMAIDX_PHYS_SYS_COH                                         3
#define NV_PMU_DMAIDX_PHYS_SYS_NCOH                                        4

/* Super-surface FB-Queue (FBQ) headers and sizing. */
#define NV_PMU_FBQ_SSMD_COUNT                                              32U
#define NV_PMU_FBQ_SSMD_SIZE                                               16U
#define NV_PMU_FBQ_CMD_COUNT                                               2U
#define NV_PMU_FBQ_CMD_NUM_ELEMENTS                                        16U
#define NV_PMU_FBQ_CMD_ELEMENT_SIZE                                        2048U
#define NV_PMU_FBQ_MSG_NUM_ELEMENTS                                        16U
#define NV_PMU_FBQ_MSG_ELEMENT_SIZE                                        64U

#define NV_PMU_SS_OFF_SSMD                                                 0x00000U
#define NV_PMU_SS_OFF_CMDQ(i)                                              \
	(NV_PMU_FBQ_SSMD_COUNT * NV_PMU_FBQ_SSMD_SIZE +                    \
	 (i) * NV_PMU_FBQ_CMD_NUM_ELEMENTS * NV_PMU_FBQ_CMD_ELEMENT_SIZE)
#define NV_PMU_SS_OFF_MSGQ                                                 \
	(NV_PMU_SS_OFF_CMDQ(NV_PMU_FBQ_CMD_COUNT))
#define NV_PMU_SS_OFF_HDR                                                  \
	(NV_PMU_SS_OFF_MSGQ +                                              \
	 NV_PMU_FBQ_MSG_NUM_ELEMENTS * NV_PMU_FBQ_MSG_ELEMENT_SIZE)

struct nv_pmu_ssmd {
	u32 id;
	u32 offset;
	u32 size;
	u32 rsvd;
};

struct nv_pmu_fbq_cmd_hdr {
	u8  element_index;
	u8  pad[3];
	u16 heap_size;
	u16 heap_offset;
};

struct nv_pmu_fbq_msg_hdr {
	u16 sequence_number;
	u16 checksum;
};

struct nv_pmu_rpc_hdr {
	u8  flags;
	u8  unit_id;
	u8  function;
	u8  pad0;
	u8  task_id;
	u8  flcn_status;
	u16 pad1;
	u32 exec_time_host_ns;
	u32 exec_time_pmu_ns;
};

#define NV_PMU_RPC_CMD_ID                                                  0x80
#define NV_PMU_RPC_MSG_ID                                                  0x80

struct nv_pmu_rpc_cmd {
	struct nvfw_falcon_cmd hdr;
	u8  cmd_type;
	u8  flags;
	u16 rpc_dmem_size;
	u32 rpc_dmem_ptr;
};

struct nv_pmu_rpc_msg {
	struct nvfw_falcon_msg hdr;
	u8  msg_type;
	u8  flags;
	u16 rpc_dmem_size;
	u32 rpc_dmem_ptr;
};

#define NV_PMU_RPC_ID_I2C_TX_QUEUE                                         0x00
#define NV_PMU_RPC_ID_I2C_RX_QUEUE                                         0x01

#define NV_PMU_I2C_FLAGS_START                                             BIT(0)
#define NV_PMU_I2C_FLAGS_RESTART                                           BIT(1)
#define NV_PMU_I2C_FLAGS_STOP                                              BIT(2)
#define NV_PMU_I2C_FLAGS_ADDR_7BIT                                         (1U << 3)
#define NV_PMU_I2C_FLAGS_INDEX_LEN(n)                                      (((u32)(n) & 0x7U) << 5)
#define NV_PMU_I2C_FLAGS_SPEED_400KHZ                                      (6U << 9)
#define NV_PMU_I2C_FLAGS_PORT(p)                                           (((u32)(p) & 0xfU) << 12)

struct nv_pmu_rpc_i2c_rx {
	struct nv_pmu_rpc_hdr hdr;
	u16 i2c_address;
	u16 size;
	u32 flags;
	u8  index[4];
	u32 segment;
	u8  data[176];
};

#define NV_PMU_RPC_ID_ACR_INIT_WPR_REGION                                  0x00
#define NV_PMU_RPC_ID_ACR_WRITE_CBC_BASE                                   0x01
#define NV_PMU_RPC_ID_ACR_BOOTSTRAP_FALCON                                 0x02
#define NV_PMU_RPC_ID_ACR_BOOTSTRAP_GR_FALCONS                             0x03

struct nv_pmu_rpc_acr_init_wpr_region {
	struct nv_pmu_rpc_hdr hdr;
	u32 wpr_region_id;
	u32 wpr_offset;
	u32 scratch;
};

struct nv_pmu_rpc_acr_write_cbc_base {
	struct nv_pmu_rpc_hdr hdr;
	u32 cbc_base;
	u32 scratch;
};

struct nv_pmu_rpc_acr_bootstrap_falcon {
	struct nv_pmu_rpc_hdr hdr;
	u32 falcon_id;
	u32 engine_instance;
	u32 engine_index_mask;
	u32 flags;
	u32 scratch;
};

struct nv_pmu_rpc_acr_bootstrap_gr_falcons {
	struct nv_pmu_rpc_hdr hdr;
	u32 falcon_id_mask;
	u32 flags;
	u32 falcon_va_mask;
	u32 wpr_base_virtual_lo;
	u32 wpr_base_virtual_hi;
	u32 scratch;
};

struct nv_pmu_init_msg_v5 {
	struct nvfw_falcon_msg hdr;
	u8  unit_id;
	u8  function;
	u32 rpc_transfer_time_lo;
	u32 rpc_transfer_time_hi;
	u8  status;
	u8  queue_phy_id[4];
	u16 queue_size[4];
	u16 queues_start;
	u16 sw_managed_area_offset;
	u16 sw_managed_area_size;
	u16 os_debug_entry_point;
	u8  brss_data[24];
} __packed;

struct nv_pmu_init_msg {
	struct nvfw_falcon_msg hdr;
#define NV_PMU_INIT_MSG_INIT                                               0x00
	u8 msg_type;

	u8 pad;
	u16 os_debug_entry_point;

	struct {
		u16 size;
		u16 offset;
		u8 index;
		u8 pad;
	} queue_info[5];

	u16 sw_managed_area_offset;
	u16 sw_managed_area_size;
};

struct nv_pmu_acr_cmd {
	struct nvfw_falcon_cmd hdr;
#define NV_PMU_ACR_CMD_INIT_WPR_REGION                                     0x00
#define NV_PMU_ACR_CMD_BOOTSTRAP_FALCON                                    0x01
#define NV_PMU_ACR_CMD_BOOTSTRAP_MULTIPLE_FALCONS                          0x03
	u8 cmd_type;
};

struct nv_pmu_acr_msg {
	struct nvfw_falcon_cmd hdr;
	u8 msg_type;
};

struct nv_pmu_acr_init_wpr_region_cmd {
	struct nv_pmu_acr_cmd cmd;
	u32 region_id;
	u32 wpr_offset;
};

struct nv_pmu_acr_init_wpr_region_msg {
	struct nv_pmu_acr_msg msg;
	u32 error_code;
};

struct nv_pmu_acr_bootstrap_falcon_cmd {
	struct nv_pmu_acr_cmd cmd;
#define NV_PMU_ACR_BOOTSTRAP_FALCON_FLAGS_RESET_YES                  0x00000000
#define NV_PMU_ACR_BOOTSTRAP_FALCON_FLAGS_RESET_NO                   0x00000001
	u32 flags;
	u32 falcon_id;
};

struct nv_pmu_acr_bootstrap_falcon_msg {
	struct nv_pmu_acr_msg msg;
	u32 falcon_id;
};

struct nv_pmu_acr_bootstrap_multiple_falcons_cmd {
	struct nv_pmu_acr_cmd cmd;
#define NV_PMU_ACR_BOOTSTRAP_MULTIPLE_FALCONS_FLAGS_RESET_YES        0x00000000
#define NV_PMU_ACR_BOOTSTRAP_MULTIPLE_FALCONS_FLAGS_RESET_NO         0x00000001
	u32 flags;
	u32 falcon_mask;
	u32 use_va_mask;
	u32 wpr_lo;
	u32 wpr_hi;
};

struct nv_pmu_acr_bootstrap_multiple_falcons_msg {
	struct nv_pmu_acr_msg msg;
	u32 falcon_mask;
};

/* PERF board-object group: VFE variables, exchanged in the super-surface. */
#define NV_PMU_PERF_RPC_BOARD_OBJ_GRP_CMD                                  0x00
#define NV_PMU_PERF_CLASS_VFE_VAR                                          0x19
#define NV_PMU_BOARD_OBJ_GRP_CMD_SET                                          0
#define NV_PMU_BOARD_OBJ_GRP_CMD_GET_STATUS                                   1
#define NV_PMU_BOARD_OBJ_GRP_TYPE_E255                                        2

#define NV_PMU_SS_OFF_VFE_VAR_SET                                      0x1a23b0U
#define NV_PMU_SS_OFF_VFE_VAR_STATUS                                   0x1d9540U
#define NV_PMU_VFE_VAR_HDR_SIZE                                           0x030U
#define NV_PMU_VFE_VAR_SET_SIZE                                           0x1e0U
#define NV_PMU_VFE_VAR_STATUS_SIZE                                        0x030U
#define NV_PMU_VFE_VAR_TYPE_FUSE                                              7

struct nv_pmu_rpc_perf_board_obj_grp_cmd {
	struct nv_pmu_rpc_hdr hdr;
	u8  class_id;
	u8  command;
	u16 rsvd;
	u32 scratch[];
};

/*
 * GP10x LS PMU RTOS (app_version 0x02525889) CLK and VOLT board-object group
 * super-surface offsets, class IDs, and RPC function numbers.
 */
#define NV_PMU_APP_VERSION_GP10X_580                                0x02525889U

#define NV_PMU_BOARDOBJGRP_CMD_RPC                                        0x00
#define NV_PMU_BOARDOBJGRP_CMD_SET                                           0
#define NV_PMU_BOARDOBJGRP_TYPE_E32                                          1
#define NV_PMU_BOARDOBJGRP_TYPE_E255                                         2

#define NV_PMU_CLK_CLASS_DOMAIN                                           0x01
#define NV_PMU_CLK_CLASS_PROG                                             0x02
#define NV_PMU_CLK_CLASS_VIN_DEVICE                                       0x03
#define NV_PMU_CLK_CLASS_FLL_DEVICE                                       0x04
#define NV_PMU_CLK_CLASS_VF_POINT                                         0x05

#define NV_PMU_CLK_RPC_LOAD                                               0x0a
#define NV_PMU_CLK_RPC_VF_CHANGE_INJECT                                   0x0b

#define NV_PMU_CLK_LOAD_FEATURE_FLL                                          1
#define NV_PMU_CLK_LOAD_FEATURE_VIN                                          2
#define NV_PMU_CLK_LOAD_FEATURE_DOMAIN                                       5
#define NV_PMU_CLK_LOAD_ACTION_FLL_LUT_PROG                               0x01U
#define NV_PMU_CLK_LOAD_ACTION_VIN_LOAD                                   0x10U

#define NV_PMU_CLK_DOMAIN_GPC2CLK                                       0x1000U
#define NV_PMU_CLK_DOMAIN_XBAR2CLK                                      0x4000U
#define NV_PMU_CLK_DOMAIN_SYS2CLK                                       0x8000U

#define NV_PMU_VOLT_CLASS_RAIL                                            0x12
#define NV_PMU_VOLT_CLASS_DEVICE                                          0x13
#define NV_PMU_VOLT_CLASS_POLICY                                          0x14
#define NV_PMU_VOLT_RPC_LOAD                                              0x03

#define NV_PMU_SS_OFF_CLK_VIN_SET                                     0x079500U
#define NV_PMU_SS_OFF_CLK_DOM_SET                                     0x079d30U
#define NV_PMU_SS_OFF_CLK_FLL_SET                                     0x07ebc0U
#define NV_PMU_SS_OFF_CLK_PROG_SET                                    0x07f3f0U
#define NV_PMU_SS_OFF_CLK_VFP_SET                                     0x08a370U
#define NV_PMU_SS_OFF_VOLT_DEV_SET                                    0x1e4b50U
#define NV_PMU_SS_OFF_VOLT_POL_SET                                    0x1e5360U
#define NV_PMU_SS_OFF_VOLT_RAIL_SET                                   0x1e5770U
#endif
