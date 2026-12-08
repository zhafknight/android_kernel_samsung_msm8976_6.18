// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Dynamic Heap Memory Sharing (DHMS / memshare) QMI server.
 *
 * Serves QMI service 0x34 (version 1, instance 1) over QRTR so remote
 * subsystems (e.g. MPSS GNSS navigation firmware) can obtain physically
 * contiguous no-map DRAM regions from HLOS.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>

#define MEM_SHARE_SERVICE_SVC_ID		0x00000034
#define MEM_SHARE_SERVICE_VERS			1
#define MEM_SHARE_SERVICE_INS_ID		1

#define MEM_ALLOC_REQ_MSG_V01			0x0020
#define MEM_ALLOC_RESP_MSG_V01			0x0020
#define MEM_FREE_REQ_MSG_V01			0x0021
#define MEM_FREE_RESP_MSG_V01			0x0021
#define MEM_ALLOC_GENERIC_REQ_MSG_V01		0x0022
#define MEM_ALLOC_GENERIC_RESP_MSG_V01		0x0022
#define MEM_FREE_GENERIC_REQ_MSG_V01		0x0023
#define MEM_FREE_GENERIC_RESP_MSG_V01		0x0023
#define MEM_QUERY_SIZE_REQ_MSG_V01		0x0024
#define MEM_QUERY_SIZE_RESP_MSG_V01		0x0024

#define MEM_SHARE_MAX_MSG_LEN_V01		1024
#define MEM_ALLOC_RESP_MAX_LEN_V01		64
#define MEM_FREE_RESP_MAX_LEN_V01		32
#define MEM_ALLOC_GENERIC_RESP_MAX_LEN_V01	800
#define MEM_FREE_GENERIC_RESP_MAX_LEN_V01	32
#define MEM_QUERY_SIZE_RESP_MAX_LEN_V01		32
#define MAX_ARR_CNT_V01				64
#define MAX_MEMSHARE_CLIENTS			8

#define DHMS_MEM_CLIENT_GPS_V01			0
#define DHMS_MEM_PROC_MPSS_V01			0

struct dhms_mem_alloc_addr_info_type_v01 {
	u64 phy_addr;
	u32 num_bytes;
};

struct mem_alloc_req_msg_v01 {
	u32 num_bytes;
	u8 block_alignment_valid;
	u32 block_alignment;
};

struct mem_alloc_resp_msg_v01 {
	u16 resp;
	u8 handle_valid;
	u64 handle;
	u8 num_bytes_valid;
	u32 num_bytes;
};

struct mem_free_req_msg_v01 {
	u64 handle;
};

struct mem_free_resp_msg_v01 {
	u16 resp;
};

struct mem_alloc_generic_req_msg_v01 {
	u32 num_bytes;
	u32 client_id;
	u32 proc_id;
	u32 sequence_id;
	u8 alloc_contiguous_valid;
	u8 alloc_contiguous;
	u8 block_alignment_valid;
	u32 block_alignment;
};

struct mem_alloc_generic_resp_msg_v01 {
	struct qmi_response_type_v01 resp;
	u8 sequence_id_valid;
	u32 sequence_id;
	u8 dhms_mem_alloc_addr_info_valid;
	u8 dhms_mem_alloc_addr_info_len;
	struct dhms_mem_alloc_addr_info_type_v01
		dhms_mem_alloc_addr_info[MAX_ARR_CNT_V01];
};

struct mem_free_generic_req_msg_v01 {
	u8 dhms_mem_alloc_addr_info_len;
	struct dhms_mem_alloc_addr_info_type_v01
		dhms_mem_alloc_addr_info[MAX_ARR_CNT_V01];
	u8 client_id_valid;
	u32 client_id;
	u8 proc_id_valid;
	u32 proc_id;
};

struct mem_free_generic_resp_msg_v01 {
	struct qmi_response_type_v01 resp;
};

struct mem_query_size_req_msg_v01 {
	u32 client_id;
	u8 proc_id_valid;
	u32 proc_id;
};

struct mem_query_size_resp_msg_v01 {
	struct qmi_response_type_v01 resp;
	u8 size_valid;
	u32 size;
};

static const struct qmi_elem_info dhms_mem_alloc_addr_info_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_8_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u64),
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
		.offset		= offsetof(struct dhms_mem_alloc_addr_info_type_v01,
					   phy_addr),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
		.offset		= offsetof(struct dhms_mem_alloc_addr_info_type_v01,
					   num_bytes),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_alloc_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_alloc_req_msg_v01, num_bytes),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_req_msg_v01,
					   block_alignment_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_req_msg_v01,
					   block_alignment),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_alloc_resp_msg_v01_ei[] = {
	{
		.data_type	= QMI_SIGNED_2_BYTE_ENUM,
		.elem_len	= 1,
		.elem_size	= sizeof(u16),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_alloc_resp_msg_v01, resp),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_resp_msg_v01, handle_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_8_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u64),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_resp_msg_v01, handle),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_resp_msg_v01,
					   num_bytes_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_resp_msg_v01, num_bytes),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_free_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_8_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u64),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_free_req_msg_v01, handle),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_free_resp_msg_v01_ei[] = {
	{
		.data_type	= QMI_SIGNED_2_BYTE_ENUM,
		.elem_len	= 1,
		.elem_size	= sizeof(u16),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_free_resp_msg_v01, resp),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_alloc_generic_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   num_bytes),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x02,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   client_id),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x03,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   proc_id),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x04,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   sequence_id),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   alloc_contiguous_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   alloc_contiguous),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   block_alignment_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_generic_req_msg_v01,
					   block_alignment),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_alloc_generic_resp_msg_v01_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	= sizeof(struct qmi_response_type_v01),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x02,
		.offset		= offsetof(struct mem_alloc_generic_resp_msg_v01, resp),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_generic_resp_msg_v01,
					   sequence_id_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_alloc_generic_resp_msg_v01,
					   sequence_id),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_generic_resp_msg_v01,
					   dhms_mem_alloc_addr_info_valid),
	},
	{
		.data_type	= QMI_DATA_LEN,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_generic_resp_msg_v01,
					   dhms_mem_alloc_addr_info_len),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= MAX_ARR_CNT_V01,
		.elem_size	= sizeof(struct dhms_mem_alloc_addr_info_type_v01),
		.array_type	= VAR_LEN_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_alloc_generic_resp_msg_v01,
					   dhms_mem_alloc_addr_info),
		.ei_array	= dhms_mem_alloc_addr_info_v01_ei,
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_free_generic_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_DATA_LEN,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_free_generic_req_msg_v01,
					   dhms_mem_alloc_addr_info_len),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= MAX_ARR_CNT_V01,
		.elem_size	= sizeof(struct dhms_mem_alloc_addr_info_type_v01),
		.array_type	= VAR_LEN_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_free_generic_req_msg_v01,
					   dhms_mem_alloc_addr_info),
		.ei_array	= dhms_mem_alloc_addr_info_v01_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_free_generic_req_msg_v01,
					   client_id_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_free_generic_req_msg_v01,
					   client_id),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_free_generic_req_msg_v01,
					   proc_id_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x11,
		.offset		= offsetof(struct mem_free_generic_req_msg_v01,
					   proc_id),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_free_generic_resp_msg_v01_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	= sizeof(struct qmi_response_type_v01),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x02,
		.offset		= offsetof(struct mem_free_generic_resp_msg_v01, resp),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_query_size_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x01,
		.offset		= offsetof(struct mem_query_size_req_msg_v01,
					   client_id),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_query_size_req_msg_v01,
					   proc_id_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_query_size_req_msg_v01,
					   proc_id),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

static const struct qmi_elem_info mem_query_size_resp_msg_v01_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	= sizeof(struct qmi_response_type_v01),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x02,
		.offset		= offsetof(struct mem_query_size_resp_msg_v01, resp),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_query_size_resp_msg_v01,
					   size_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.array_type	= NO_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct mem_query_size_resp_msg_v01, size),
	},
	{
		.data_type	= QMI_EOTI,
		.array_type	= NO_ARRAY,
		.tlv_type	= QMI_COMMON_TLV_TYPE,
	},
};

struct memshare_client {
	u32 client_id;
	u32 proc_id;
	phys_addr_t base;
	u32 size;
};

struct qcom_memshare {
	struct device *dev;
	struct qmi_handle qmi;
	struct mutex lock;
	struct memshare_client clients[MAX_MEMSHARE_CLIENTS];
	unsigned int num_clients;
};

static struct memshare_client *memshare_find_client(struct qcom_memshare *ms,
						    u32 client_id, u32 proc_id)
{
	unsigned int i;

	for (i = 0; i < ms->num_clients; i++) {
		if (ms->clients[i].client_id == client_id &&
		    ms->clients[i].proc_id == proc_id)
			return &ms->clients[i];
	}

	return NULL;
}

static void memshare_handle_alloc_req(struct qmi_handle *qmi,
				      struct sockaddr_qrtr *sq,
				      struct qmi_txn *txn,
				      const void *decoded)
{
	struct qcom_memshare *ms = container_of(qmi, struct qcom_memshare, qmi);
	const struct mem_alloc_req_msg_v01 *req = decoded;
	struct mem_alloc_resp_msg_v01 resp = {};
	struct memshare_client *cl;
	int ret;

	mutex_lock(&ms->lock);
	cl = memshare_find_client(ms, DHMS_MEM_CLIENT_GPS_V01, DHMS_MEM_PROC_MPSS_V01);
	if (cl && req->num_bytes <= cl->size) {
		resp.resp = QMI_RESULT_SUCCESS_V01;
		resp.handle_valid = 1;
		resp.handle = cl->base;
		resp.num_bytes_valid = 1;
		resp.num_bytes = req->num_bytes ? req->num_bytes : cl->size;
		dev_info(ms->dev, "alloc req=%u -> pa=%pa size=%u\n",
			 req->num_bytes, &cl->base, resp.num_bytes);
	} else {
		resp.resp = QMI_RESULT_FAILURE_V01;
		dev_warn(ms->dev, "alloc req=%u failed (no pool)\n", req->num_bytes);
	}
	mutex_unlock(&ms->lock);

	ret = qmi_send_response(qmi, sq, txn, MEM_ALLOC_RESP_MSG_V01,
				MEM_ALLOC_RESP_MAX_LEN_V01,
				mem_alloc_resp_msg_v01_ei, &resp);
	if (ret < 0)
		dev_err(ms->dev, "failed to send alloc resp: %d\n", ret);
}

static void memshare_handle_free_req(struct qmi_handle *qmi,
				     struct sockaddr_qrtr *sq,
				     struct qmi_txn *txn,
				     const void *decoded)
{
	struct qcom_memshare *ms = container_of(qmi, struct qcom_memshare, qmi);
	const struct mem_free_req_msg_v01 *req = decoded;
	struct mem_free_resp_msg_v01 resp = { .resp = QMI_RESULT_SUCCESS_V01 };
	int ret;

	dev_info(ms->dev, "free handle=0x%llx\n", req->handle);

	ret = qmi_send_response(qmi, sq, txn, MEM_FREE_RESP_MSG_V01,
				MEM_FREE_RESP_MAX_LEN_V01,
				mem_free_resp_msg_v01_ei, &resp);
	if (ret < 0)
		dev_err(ms->dev, "failed to send free resp: %d\n", ret);
}

static void memshare_handle_alloc_generic_req(struct qmi_handle *qmi,
					      struct sockaddr_qrtr *sq,
					      struct qmi_txn *txn,
					      const void *decoded)
{
	struct qcom_memshare *ms = container_of(qmi, struct qcom_memshare, qmi);
	const struct mem_alloc_generic_req_msg_v01 *req = decoded;
	struct mem_alloc_generic_resp_msg_v01 *resp;
	struct memshare_client *cl;
	int ret;

	resp = kzalloc(sizeof(*resp), GFP_KERNEL);
	if (!resp)
		return;

	mutex_lock(&ms->lock);
	cl = memshare_find_client(ms, req->client_id, req->proc_id);
	resp->sequence_id_valid = 1;
	resp->sequence_id = req->sequence_id;

	if (cl && req->num_bytes <= cl->size) {
		resp->resp.result = QMI_RESULT_SUCCESS_V01;
		resp->resp.error = QMI_ERR_NONE_V01;
		resp->dhms_mem_alloc_addr_info_valid = 1;
		resp->dhms_mem_alloc_addr_info_len = 1;
		resp->dhms_mem_alloc_addr_info[0].phy_addr = cl->base;
		resp->dhms_mem_alloc_addr_info[0].num_bytes = cl->size;
		dev_info(ms->dev,
			 "alloc_generic client=%u proc=%u seq=%u req=%u -> pa=%pa size=%u\n",
			 req->client_id, req->proc_id, req->sequence_id,
			 req->num_bytes, &cl->base, cl->size);
	} else {
		resp->resp.result = QMI_RESULT_FAILURE_V01;
		resp->resp.error = QMI_ERR_NO_MEMORY_V01;
		dev_warn(ms->dev,
			 "alloc_generic client=%u proc=%u seq=%u req=%u rejected (avail=%u)\n",
			 req->client_id, req->proc_id, req->sequence_id,
			 req->num_bytes, cl ? cl->size : 0);
	}
	mutex_unlock(&ms->lock);

	ret = qmi_send_response(qmi, sq, txn, MEM_ALLOC_GENERIC_RESP_MSG_V01,
				MEM_ALLOC_GENERIC_RESP_MAX_LEN_V01,
				mem_alloc_generic_resp_msg_v01_ei, resp);
	if (ret < 0)
		dev_err(ms->dev, "failed to send alloc_generic resp: %d\n", ret);

	kfree(resp);
}

static void memshare_handle_free_generic_req(struct qmi_handle *qmi,
					     struct sockaddr_qrtr *sq,
					     struct qmi_txn *txn,
					     const void *decoded)
{
	struct qcom_memshare *ms = container_of(qmi, struct qcom_memshare, qmi);
	const struct mem_free_generic_req_msg_v01 *req = decoded;
	struct mem_free_generic_resp_msg_v01 resp = {};
	int ret;

	resp.resp.result = QMI_RESULT_SUCCESS_V01;
	resp.resp.error = QMI_ERR_NONE_V01;

	dev_info(ms->dev, "free_generic client=%u(v=%u) proc=%u(v=%u) count=%u\n",
		 req->client_id, req->client_id_valid,
		 req->proc_id, req->proc_id_valid,
		 req->dhms_mem_alloc_addr_info_len);

	ret = qmi_send_response(qmi, sq, txn, MEM_FREE_GENERIC_RESP_MSG_V01,
				MEM_FREE_GENERIC_RESP_MAX_LEN_V01,
				mem_free_generic_resp_msg_v01_ei, &resp);
	if (ret < 0)
		dev_err(ms->dev, "failed to send free_generic resp: %d\n", ret);
}

static void memshare_handle_query_size_req(struct qmi_handle *qmi,
					   struct sockaddr_qrtr *sq,
					   struct qmi_txn *txn,
					   const void *decoded)
{
	struct qcom_memshare *ms = container_of(qmi, struct qcom_memshare, qmi);
	const struct mem_query_size_req_msg_v01 *req = decoded;
	struct mem_query_size_resp_msg_v01 resp = {};
	struct memshare_client *cl;
	u32 proc_id = req->proc_id_valid ? req->proc_id : DHMS_MEM_PROC_MPSS_V01;
	int ret;

	mutex_lock(&ms->lock);
	cl = memshare_find_client(ms, req->client_id, proc_id);
	resp.resp.result = QMI_RESULT_SUCCESS_V01;
	resp.resp.error = QMI_ERR_NONE_V01;
	resp.size_valid = 1;
	resp.size = cl ? cl->size : 0;
	mutex_unlock(&ms->lock);

	dev_info(ms->dev, "query_size client=%u proc=%u -> size=0x%x\n",
		 req->client_id, proc_id, resp.size);

	ret = qmi_send_response(qmi, sq, txn, MEM_QUERY_SIZE_RESP_MSG_V01,
				MEM_QUERY_SIZE_RESP_MAX_LEN_V01,
				mem_query_size_resp_msg_v01_ei, &resp);
	if (ret < 0)
		dev_err(ms->dev, "failed to send query_size resp: %d\n", ret);
}

static const struct qmi_msg_handler qcom_memshare_handlers[] = {
	{
		.type		= QMI_REQUEST,
		.msg_id		= MEM_ALLOC_REQ_MSG_V01,
		.ei		= mem_alloc_req_msg_v01_ei,
		.decoded_size	= sizeof(struct mem_alloc_req_msg_v01),
		.fn		= memshare_handle_alloc_req,
	},
	{
		.type		= QMI_REQUEST,
		.msg_id		= MEM_FREE_REQ_MSG_V01,
		.ei		= mem_free_req_msg_v01_ei,
		.decoded_size	= sizeof(struct mem_free_req_msg_v01),
		.fn		= memshare_handle_free_req,
	},
	{
		.type		= QMI_REQUEST,
		.msg_id		= MEM_ALLOC_GENERIC_REQ_MSG_V01,
		.ei		= mem_alloc_generic_req_msg_v01_ei,
		.decoded_size	= sizeof(struct mem_alloc_generic_req_msg_v01),
		.fn		= memshare_handle_alloc_generic_req,
	},
	{
		.type		= QMI_REQUEST,
		.msg_id		= MEM_FREE_GENERIC_REQ_MSG_V01,
		.ei		= mem_free_generic_req_msg_v01_ei,
		.decoded_size	= sizeof(struct mem_free_generic_req_msg_v01),
		.fn		= memshare_handle_free_generic_req,
	},
	{
		.type		= QMI_REQUEST,
		.msg_id		= MEM_QUERY_SIZE_REQ_MSG_V01,
		.ei		= mem_query_size_req_msg_v01_ei,
		.decoded_size	= sizeof(struct mem_query_size_req_msg_v01),
		.fn		= memshare_handle_query_size_req,
	},
	{}
};

static int qcom_memshare_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *child, *rmem_np;
	struct reserved_mem *rmem;
	struct qcom_memshare *ms;
	int ret;

	ms = devm_kzalloc(dev, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;

	ms->dev = dev;
	mutex_init(&ms->lock);

	for_each_available_child_of_node(dev->of_node, child) {
		struct memshare_client *cl;
		u32 client_id, proc_id = DHMS_MEM_PROC_MPSS_V01;

		if (ms->num_clients >= MAX_MEMSHARE_CLIENTS) {
			of_node_put(child);
			break;
		}

		ret = of_property_read_u32(child, "qcom,client-id", &client_id);
		if (ret) {
			dev_warn(dev, "child %pOF missing qcom,client-id\n", child);
			continue;
		}
		of_property_read_u32(child, "qcom,proc-id", &proc_id);

		rmem_np = of_parse_phandle(child, "memory-region", 0);
		if (!rmem_np) {
			dev_warn(dev, "child %pOF missing memory-region\n", child);
			continue;
		}

		rmem = of_reserved_mem_lookup(rmem_np);
		of_node_put(rmem_np);
		if (!rmem) {
			dev_warn(dev, "child %pOF failed reserved-mem lookup\n", child);
			continue;
		}

		cl = &ms->clients[ms->num_clients++];
		cl->client_id = client_id;
		cl->proc_id = proc_id;
		cl->base = rmem->base;
		cl->size = rmem->size;

		dev_info(dev, "registered client=%u proc=%u pool=%pa size=0x%x\n",
			 cl->client_id, cl->proc_id, &cl->base, cl->size);
	}

	if (!ms->num_clients)
		return dev_err_probe(dev, -EINVAL, "no memshare client pools configured\n");

	ret = qmi_handle_init(&ms->qmi, MEM_SHARE_MAX_MSG_LEN_V01,
			      NULL, qcom_memshare_handlers);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init QMI handle\n");

	ret = qmi_add_server(&ms->qmi, MEM_SHARE_SERVICE_SVC_ID,
			     MEM_SHARE_SERVICE_VERS, MEM_SHARE_SERVICE_INS_ID);
	if (ret) {
		qmi_handle_release(&ms->qmi);
		return dev_err_probe(dev, ret, "failed to register DHMS QMI server\n");
	}

	platform_set_drvdata(pdev, ms);
	dev_info(dev, "DHMS QMI service 0x%x (v%u.%u) ready with %u client(s)\n",
		 MEM_SHARE_SERVICE_SVC_ID, MEM_SHARE_SERVICE_VERS,
		 MEM_SHARE_SERVICE_INS_ID, ms->num_clients);

	return 0;
}

static void qcom_memshare_remove(struct platform_device *pdev)
{
	struct qcom_memshare *ms = platform_get_drvdata(pdev);

	qmi_handle_release(&ms->qmi);
}

static const struct of_device_id qcom_memshare_of_match[] = {
	{ .compatible = "qcom,memshare" },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_memshare_of_match);

static struct platform_driver qcom_memshare_driver = {
	.probe	= qcom_memshare_probe,
	.remove	= qcom_memshare_remove,
	.driver	= {
		.name		= "qcom-memshare",
		.of_match_table	= qcom_memshare_of_match,
	},
};
module_platform_driver(qcom_memshare_driver);

MODULE_DESCRIPTION("Qualcomm Dynamic Heap Memory Sharing (DHMS) QMI Service");
MODULE_LICENSE("GPL");
