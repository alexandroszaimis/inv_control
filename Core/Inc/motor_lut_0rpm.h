/**
 * @file motor_lut_0rpm.h
 * @brief Motor parameter Look-Up Tables at Speed = 0 RPM
 *        Indexed by Stator Phase Current Peak (A)
 *
 * Source: A23700DD_T80C_Ldq.xlsx
 * Speed point: 0 RPM (first row of each table)
 * Table size: 21 points
 *
 * Units:
 *   Stator_Current_Phase_Peak : A
 *   Ld                        : mH
 *   Lq                        : mH
 *   PM_Flux_Linkage           : mVs
 */

#ifndef MOTOR_LUT_0RPM_H
#define MOTOR_LUT_0RPM_H

#include <stdint.h>

/* Number of LUT entries */
#define MOTOR_LUT_SIZE  (21U)

/**
 * Stator Phase Current Peak axis [A]
 * Index variable for all LUTs below.
 */
static const float Stator_Current_Phase_Peak_LUT[MOTOR_LUT_SIZE] =
{
    0.000000f, 4.286607f, 8.573214f, 12.859821f,
    17.146428f, 21.433035f, 25.719643f, 30.006250f,
    34.292856f, 38.579463f, 42.866071f, 47.152678f,
    51.439285f, 55.725892f, 60.012499f, 64.299106f,
    68.585713f, 72.872320f, 77.158927f, 81.445534f,
    85.732141f
};

/**
 * d-axis inductance Ld [mH]
 * Indexed by Stator_Current_Phase_Peak_LUT
 */
static const float Ld_LUT[MOTOR_LUT_SIZE] =
{
    0.948500f, 0.980614f, 0.940077f, 0.907879f,
    0.882627f, 0.862914f, 0.847562f, 0.835649f,
    0.826384f, 0.818937f, 0.812065f, 0.804969f,
    0.797240f, 0.788635f, 0.779251f, 0.769136f,
    0.758287f, 0.746690f, 0.734356f, 0.721354f,
    0.707828f
};

/**
 * q-axis inductance Lq [mH]
 * Indexed by Stator_Current_Phase_Peak_LUT
 */
static const float Lq_LUT[MOTOR_LUT_SIZE] =
{
    1.137585f, 1.161131f, 1.138945f, 1.118173f,
    1.098597f, 1.079902f, 1.061750f, 1.043811f,
    1.025700f, 1.007084f, 0.987972f, 0.968453f,
    0.948641f, 0.928557f, 0.908233f, 0.887679f,
    0.866893f, 0.845880f, 0.824672f, 0.803349f,
    0.782045f
};

/**
 * Permanent Magnet Flux Linkage [mVs]
 * Indexed by Stator_Current_Phase_Peak_LUT
 */
static const float PM_Flux_Linkage_LUT[MOTOR_LUT_SIZE] =
{
    47.229327f, 47.214318f, 47.051467f, 46.755872f,
    46.343160f, 45.829169f, 45.229649f, 44.560000f,
    43.834687f, 43.066305f, 42.263893f, 41.435264f,
    40.588481f, 39.730684f, 38.867345f, 38.002799f,
    37.141154f, 36.286628f, 35.443962f, 34.618914f,
    33.818656f
};

#endif /* MOTOR_LUT_0RPM_H */
