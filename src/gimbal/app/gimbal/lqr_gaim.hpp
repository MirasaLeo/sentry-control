#pragma once
#if defined (LQR_CTRL)

#include <array>

// States: [e_psi, e_psi_dot, theta2, theta2_dot, e_pitch, e_pitch_dot]
// Inputs: [tau_small_yaw, tau_big_yaw, tau_pitch]
constexpr std::array<float, 18> NORMAL_LQR_K_MATRIX = {
    289.994883f, 9.543400f, 23.577319f, 1.053946f, -0.000000f, -0.000000f, // Row 0: Small Yaw
     112.380635f, 4.684908f, -61.745682f, -3.366875f, 0.000000f, 0.000000f, // Row 1: Big Yaw
     0.000000f, 0.000000f, -0.000000f, -0.000000f, 150.000000f, 5.000000f  // Row 2: Pitch
};

constexpr std::array<float, 18> BIG_YAW_QUICK_LQR_K_MATRIX = {
    91.000970f, 13.008435f, 215.087766f, 2.453784f, 0.000000f, 0.000000f, // Row 0: Small Yaw
    107.665766f, 15.952568f, -780.903304f, -13.663671f, 0.000000f, 0.000000f, // Row 1: Big Yaw
    0.000000f, 0.000000f, -0.000000f, -0.000000f, 150.000000f, 5.000000f  // Row 2: Pitch
};

#endif
