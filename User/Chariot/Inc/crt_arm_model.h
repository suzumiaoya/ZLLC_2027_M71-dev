/**
 * @file crt_arm_model.h
 * @brief Auto-generated URDF model parameters from M71_predev_with_mass.urdf
 *        Chain: base_link -> TCP_Link (joint_num=7, dof=6)
 *        Calibrated equal-density mass/inertia scales: L2 x1.28, L3~L6 x1.20, TCP x0.80 (0.40 kg)
 *
 * Usage:
 *   - Include this header anywhere to reference `extern const Struct_URDF_Model RoboticArm_URDF_Model;`
 *   - Define `#define ROBOTICARM_URDF_MODEL_DEFINE` before including this header in EXACTLY ONE `.cpp` file.
 */

#ifndef ROBOTICARM_URDF_MODEL_H
#define ROBOTICARM_URDF_MODEL_H

#include "alg_urdf_kinematics.h"

static constexpr uint8_t RoboticArm_URDF_JOINT_NUM = 7U;
static constexpr uint8_t RoboticArm_URDF_DOF = 6U;

extern const Struct_URDF_Joint RoboticArm_URDF_Joints[RoboticArm_URDF_JOINT_NUM];
extern const Struct_URDF_Model RoboticArm_URDF_Model;

#ifdef ROBOTICARM_URDF_MODEL_DEFINE

const Struct_URDF_Joint RoboticArm_URDF_Joints[RoboticArm_URDF_JOINT_NUM] = {
    // [0] J1 (base_link -> L1, type=revolute, q_idx=0)
    {
        URDF_Joint_Type_REVOLUTE,
        0,
        {0.0f, 0.0f, 0.017f},
        {
            1.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f,
            0.0f, 0.0f, 1.0f
        },
        {0.0f, 0.0f, 1.0f},
        -0.78539f,
        1.5708f,
        1.29562898f,
        {0.000802036573f, -0.0368014556f, 0.0720469351f},
        {0.000962377319f, -3.7983763e-08f, -7.12943182e-06f, 0.00141670791f, 1.3739751e-07f, 0.00113754934f}
    },
    // [1] J2 (L1 -> L2, type=revolute, q_idx=1)
    {
        URDF_Joint_Type_REVOLUTE,
        1,
        {0.0f, 0.0007f, 0.084f},
        {
            -1.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f,
            0.0f, 1.0f, 0.0f
        },
        {0.0f, 0.0f, 1.0f},
        0.0f,
        1.7279f,
        1.04229777f,
        {0.286949538f, -3.3240542e-05f, 0.0027722045f},
        {0.000421589555f, -4.53747584e-07f, 3.05624448e-05f, 0.00416218163f, -5.502784e-08f, 0.00422648282f}
    },
    // [2] J3 (L2 -> L3, type=revolute, q_idx=2)
    {
        URDF_Joint_Type_REVOLUTE,
        2,
        {0.385f, 0.0f, 0.0f},
        {
            -3.49148134e-15f, -1.0f, 0.0f,
            1.0f, -3.49148134e-15f, 0.0f,
            0.0f, 0.0f, 1.0f
        },
        {0.0f, 0.0f, 1.0f},
        -3.1416f,
        0.0f,
        0.974765286f,
        {0.0495929539f, 0.191507423f, 0.0141280833f},
        {0.0023293525f, -2.488247e-08f, 8.6119908e-10f, 0.000585274656f, -1.35411221e-06f, 0.00231229195f}
    },
    // [3] J4 (L3 -> L4, type=revolute, q_idx=3)
    {
        URDF_Joint_Type_REVOLUTE,
        3,
        {0.057f, 0.32f, 0.0003f},
        {
            1.0f, 0.0f, 0.0f,
            0.0f, -3.49148134e-15f, 1.0f,
            0.0f, -1.0f, -3.49148134e-15f
        },
        {0.0f, 0.0f, 1.0f},
        -2.618f,
        2.618f,
        0.461071184f,
        {0.00727821715f, -0.00545245034f, 0.0425828872f},
        {0.000272739504f, -7.42024153e-08f, 7.29318635e-06f, 0.000224738904f, 3.37114253e-07f, 0.000164869858f}
    },
    // [4] J5 (L4 -> L5, type=revolute, q_idx=4)
    {
        URDF_Joint_Type_REVOLUTE,
        4,
        {0.0f, 0.0f, 0.144f},
        {
            -3.49148134e-15f, -1.0f, -3.49148134e-15f,
            0.0f, -3.49148134e-15f, 1.0f,
            -1.0f, 3.49148134e-15f, 1.21904419e-29f
        },
        {0.0f, 0.0f, 1.0f},
        -1.5708f,
        1.5708f,
        0.521620618f,
        {-0.00519731545f, 0.0200802112f, -0.0012058227f},
        {0.000183789692f, -8.17896102e-08f, -4.10045708e-11f, 9.52489736e-05f, 7.79739679e-10f, 0.000134865904f}
    },
    // [5] J6 (L5 -> L6, type=continuous, q_idx=5)
    {
        URDF_Joint_Type_CONTINUOUS,
        5,
        {-0.0279f, 0.0f, 0.0f},
        {
            -3.49148134e-15f, -3.49148134e-15f, -1.0f,
            -1.0f, 1.21904419e-29f, 3.49148134e-15f,
            0.0f, 1.0f, -3.49148134e-15f
        },
        {0.0f, 0.0f, 1.0f},
        -6.28f,
        6.28f,
        0.246481612f,
        {0.000643868889f, 2.17485535e-15f, 0.0269254561f},
        {4.52176265e-05f, 5.17487264e-06f, -4.03019124e-21f, 0.00017768914f, -4.50285587e-13f, 0.000177366137f}
    },
    // [6] TCP (L6 -> TCP_Link, type=fixed, q_idx=-1)
    {
        URDF_Joint_Type_FIXED,
        -1,
        {0.0f, 0.0f, 0.063f},
        {
            -3.49148134e-15f, -1.0f, 3.49148134e-15f,
            0.0f, -3.49148134e-15f, -1.0f,
            1.0f, -3.49148134e-15f, 1.21904419e-29f
        },
        {0.0f, 0.0f, 0.0f},
        0.0f,
        0.0f,
        0.400018552f,
        {1.97103933e-07f, 1.74323636e-06f, 0.0145582889f},
        {0.00130140054f, 4.17527255e-09f, -1.90053391e-09f, 0.00130141021f, -1.35902988e-09f, 0.000465736314f}
    }
};

const Struct_URDF_Model RoboticArm_URDF_Model = {
    RoboticArm_URDF_JOINT_NUM,
    RoboticArm_URDF_DOF,
    RoboticArm_URDF_Joints
};

#endif // ROBOTICARM_URDF_MODEL_DEFINE

#endif // ROBOTICARM_URDF_MODEL_H
