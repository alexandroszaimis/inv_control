/*
 * manage_data.c
 *
 *  Created on: Nov 8, 2025
 *      Author: alexa
 */
#include "log_data.h"

// Types must be visible to all TUs
typedef enum {
    SRC_F32,
    SRC_F64,
    SRC_U32,
    SRC_S16,
    SRC_U16,
    SRC_S8,
    SRC_U8,
    SRC_TIME_MS,
    SRC_TIME_US,
    SRC_U16_BUF_STREAM   // NEW: stream one uint16 from a buffer using a runtime index
} src_t;

typedef struct {
    src_t       kind;
    const void *ptr;   // main pointer: value pointer OR buffer base for stream
    const void *aux;   // NEW: extra pointer (e.g. pointer to index variable for stream)
    double      scale;
    uint8_t     rshift;
} log_entry_t;


// ---------------------- HELPERS ----------------------

int16_t clamp_s16(int32_t x){
    return (x > 32767) ? 32767 : (x < -32768 ? -32768 : (int16_t)x);
}
uint16_t clamp_u16(int32_t x){
    return (x < 0) ? 0 : (x > 65535 ? 65535 : (uint16_t)x);
}

// Main encoder (convert any source -> uint16_t wire format)
uint16_t encode(const log_entry_t *e)
{
    switch (e->kind)
    {
    case SRC_F32: {
        float v = *(const float*)e->ptr;
        int32_t q = (int32_t)(v * e->scale);
        int32_t s = e->rshift ? (q >> e->rshift) : q;
        return (uint16_t)s;
    }
    case SRC_F64: {
        double v = *(const double*)e->ptr;
        int64_t q = (int64_t)(v * e->scale);
        int64_t s = e->rshift ? (q >> e->rshift) : q;
        return (uint16_t)s;
    }
    case SRC_U32: {
        uint32_t v = *(const uint32_t*)e->ptr;
        return (uint16_t)clamp_u16((int32_t)v);
    }
    case SRC_S16: {
        int32_t v = *(const int16_t*)e->ptr;
        return (uint16_t)v;
    }
    case SRC_U16: {
        uint32_t v = *(const uint16_t*)e->ptr;
        return (uint16_t)v;
    }
    case SRC_S8: {
        int8_t v = *(const int8_t*)e->ptr;
        return (uint16_t)v;
    }
    case SRC_U8: {
        uint8_t v = *(const uint8_t*)e->ptr;
        return (uint16_t)v;
    }
    case SRC_TIME_MS: {
        uint32_t t = TIME_MS();
        return (uint16_t)(t & 0xFFFF);
    }
    case SRC_TIME_US: {
        uint32_t t = TIME_US();
        return (uint16_t)(t & 0xFFFF);
    }

    // NEW: stream buffer element based on runtime index pointer
    // Sends buf[*idx] and then increments *idx (wraps at OFFSET_BUF_SIZE).
    // Receiver format unchanged: still one uint16 each frame.
    case SRC_U16_BUF_STREAM: {
        const uint16_t *buf = (const uint16_t*)e->ptr;
        volatile uint16_t *pidx = (volatile uint16_t*)e->aux;

        uint16_t idx = *pidx;
        uint16_t v   = buf[idx];

        idx++;
        if (idx >= OFFSET_BUF_SIZE) idx = 0;
        *pidx = idx;

        return v;
    }

    default:
        return 0;
    }
}

// ---------------------- MACROS ----------------------

#define F32(p,sc,sh)        (log_entry_t){ SRC_F32, (const void*)(p), 0, (sc), (sh)}
#define F64(p,sc,sh)        (log_entry_t){ SRC_F64, (const void*)(p), 0, (sc), (sh)}
#define U32(p)              (log_entry_t){ SRC_U32, (const void*)(p), 0, 0.0, 0}
#define S16(p)              (log_entry_t){ SRC_S16, (const void*)(p), 0, 0.0, 0}
#define U16(p)              (log_entry_t){ SRC_U16, (const void*)(p), 0, 0.0, 0}
#define U8(p)               (log_entry_t){ SRC_U8,  (const void*)(p), 0, 0.0, 0}
#define TIME_16MS()         (log_entry_t){ SRC_TIME_MS, 0, 0, 0.0, 0 }
#define TIME_16US()         (log_entry_t){ SRC_TIME_US, 0, 0, 0.0, 0 }

// NEW: stream one uint16 per message from a buffer using an index variable
#define U16_STREAM(buf_base, idx_ptr) \
                            (log_entry_t){ SRC_U16_BUF_STREAM, (const void*)(buf_base), (const void*)(idx_ptr), 0.0, 0 }

// ---------------------- LOG TABLE ----------------------
uint16_t msgcnt;
uint16_t msgtoggle;
uint16_t offset_buf_idx;

log_entry_t LOG_TABLE[] = {
        TIME_16US(),
        TIME_16MS(),
        U16(&msgcnt),
        U16(&msgtoggle),
        F32(&foc_out.Id_ref, 1, 8),
        F32(&foc_out.Iq_ref, 1, 8),
        F32(&foc_out.Id, 1, 8),
        F32(&foc_out.Iq, 1, 8),
        F32(&pwrlim.psi_ref, 1, 8),
        F32(&pwrlim.trq_ref, 1, 8),
        F32(&pwrlim.psi_actual, 1, 8),
        F32(&pwrlim.trq_actual, 1, 8),
        F32(&dtc.psi_ref, 1, 8),
        F32(&dtc.trq_ref, 1, 8),
        F32(&dtc.psi_actual, 1, 8),
        F32(&dtc.trq_actual, 1, 8),
        U16(&dtc.sector),
        U16(&dtc.vector),
        F32(&foc_out.Ia_ph, 1, 8),
        F32(&foc_out.Ib_ph, 1, 8),
        F32(&foc_out.I1, 1, 8),
        F32(&foc_out.I2, 1, 8),
        F32(&foc_out.I3, 1, 8),
        F64(&foc_out.V1_inj, 1, 8),
        F64(&foc_out.V2_inj, 1, 8),
        F64(&foc_out.V3_inj, 1, 8),
		F64(&foc_out.V1, 1, 8),
		F64(&foc_out.V2, 1, 8),
		F64(&foc_out.V3, 1, 8),
		F64(&ctrl.Vd_nonsat, 1, 8),
		F64(&ctrl.Vq_nonsat, 1, 8),
		F64(&ctrl.Vd_sat, 1, 8),
		F64(&ctrl.Vq_sat, 1, 8),
		F32(&ctrl.dec_d, 1, 8),
		F32(&ctrl.dec_q, 1, 8),
		F32(&ctrl.Ld, 1, 8),
		F32(&ctrl.Lq, 1, 8),
		F64(&foc_out.psi_d, 1, 8),
		F32(&ctrl.Ed, 1, 8),
		F32(&ctrl.Eq, 1, 8),
        F32(&pwrlim.pwr_ref, 1, 8),
        F32(&pwrlim.pwr_actual, 1, 8),
        S16(&ctrl.velocity_request),
        S16(&foc_out.motor_rpm),
        S16(&foc_out.motor_rpm_actual),
        F32(&foc_out.Vdc, 1, 8),
        U16(&TIM1->CCR1),
        U16(&TIM1->CCR2),
        U16(&TIM1->CCR3),
        U16(&dtc.sw_table_out[0]),
        U16(&dtc.sw_table_out[1]),
        U16(&dtc.sw_table_out[2]),
        U32(&dtc_fsw_actual[0]),
        U32(&dtc_fsw_actual[1]),
        U32(&dtc_fsw_actual[2]),
        U32(&dtc_fsw_actual[3]),
		F32(&theta_enc, 1, 8),
		F32(&dtc.psi_angle, 1, 8),
		F32(&foc_out.phi, 1 , 8),
		F32(&pll.theta, 1 , 8),
		F32(&pll.wr, 1 , 8),
		F32(&vref_f32, 1, 8),
        // --- FIX: stream the whole offset_buf, one element per log message ---
        U16_STREAM(offset_buf, &offset_buf_idx),  // sends offset_buf[offset_buf_idx] then increments/wraps
        U16(&offset_buf_idx)                      // still send index (receiver format unchanged)
};

#define LOG_TABLE_COUNT (sizeof(LOG_TABLE)/sizeof(LOG_TABLE[0]))

// ---------------------- SLOTS ----------------------

uint8_t slot_map[MAX_LOG_CHANNELS];   // each entry = index into LOG_TABLE

uint8_t res_of_flag;

// Change one slot at runtime (GUI, etc.)
void set_slot(uint8_t slot, uint8_t table_idx){
    if (slot < settings.log_channels && table_idx < LOG_TABLE_COUNT)
        slot_map[slot] = table_idx;
}

void get_log_buf(uint16_t *out)
{
    for (uint8_t i = 0; i < settings.log_channels; ++i) {
        const log_entry_t *e = &LOG_TABLE[ slot_map[i] ];
        out[i] = encode(e);
    }
}

void logger_init_table()
{
    if(settings.log_channels > MAX_LOG_CHANNELS) settings.log_channels = MAX_LOG_CHANNELS;

    for(int i=0; i<settings.log_channels; i++)
        set_slot(i, settings.log_slot[i]);

    for(int i=0; i<LOG_TABLE_COUNT; i++)
    {
        if(LOG_TABLE[i].kind == SRC_F32 || LOG_TABLE[i].kind == SRC_F64)
            LOG_TABLE[i].scale = settings.log_scales[i];
    }
}

// Optional helper if you want to restart streaming from the beginning
void offset_stream_reset(void)
{
    offset_buf_idx = 0;
}
