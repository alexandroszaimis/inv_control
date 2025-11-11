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
    SRC_TIME_US
} src_t;

typedef struct {
    src_t       kind;
    const void *ptr;   // ignored for time kinds
    double      scale;
    uint8_t     rshift;
} log_entry_t;


// ---------------------- HELPERS ----------------------

inline int16_t clamp_s16(int32_t x){
    return (x > 32767) ? 32767 : (x < -32768 ? -32768 : (int16_t)x);
}
inline uint16_t clamp_u16(int32_t x){
    return (x < 0) ? 0 : (x > 65535 ? 65535 : (uint16_t)x);
}

// Main encoder (convert any source -> uint16_t wire format)
inline uint16_t encode(const log_entry_t *e)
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
        return (uint16_t)v;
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
    default:
        return 0;
    }
}

// ---------------------- MACROS ----------------------

#define F32(p,sc,sh)   (log_entry_t){ SRC_F32, (const void*)(p), (sc), (sh)}
#define F64(p,sc,sh)   (log_entry_t){ SRC_F64, (const void*)(p), (sc), (sh)}
#define U32(p)             (log_entry_t){ SRC_U32, (const void*)(p), 0.0, 0}
#define S16(p)         (log_entry_t){ SRC_S16, (const void*)(p), 0.0, 0}
#define U16(p)             (log_entry_t){ SRC_U16, (const void*)(p), 0.0, 0}
#define U8(p)              (log_entry_t){ SRC_U8,  (const void*)(p), 0.0, 0}
#define TIME_16MS()     (log_entry_t){ SRC_TIME_MS, 0, 0.0, 0 }
#define TIME_16US()     (log_entry_t){ SRC_TIME_US, 0, 0.0, 0 }
// ---------------------- LOG TABLE ----------------------
uint16_t msgcnt;
uint16_t msgtoggle;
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
		F32(&pwrlim.pwr_ref,1, 8),
		F32(&pwrlim.pwr_actual, 1, 8),
		S16(&ctrl.velocity_request),
		S16(&foc_out.motor_rpm),
		S16(&foc_out.motor_rpm_actual),
		F32(&foc_out.Vdc, 1, 8),
		U16(&TIM1->CCR1),
		U16(&TIM1->CCR2),
		U16(&TIM1->CCR3)

};

#define LOG_TABLE_COUNT sizeof(LOG_TABLE)/sizeof(LOG_TABLE[0])

// ---------------------- SLOTS ----------------------

uint8_t slot_map[MAX_LOG_CHANNELS];   // each entry = index into LOG_TABLE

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

//("data_logger_ts_div","u32","s/Fs_trq"),
//("log_scales[100]","f32","—"),  # array of 100 f32
//("log_slot[LOG_N_CHANNELS]","u8","—"),
//("log_channels","u8","—"),
//("params_init_key","u32","—"),
//
//first of all each time you connect the gui to the com port, it will automatically request the device settings.
//i have added these variables in the settings.
//i want you to break the settings tab in two sub tabs. the first will be the settings that we have as of now, the second will be the log settings. in there you will have a drop down menu that has the lenght of the log_channels value. eg if log chanels is 5 it will have options from 1 to 5. then if i say choose 4 channels then below you will show me log slots for every channel. 4 channels means show 4 slots.
//
//here is the whole gui code, make the adjustments and give me a complete new gui
