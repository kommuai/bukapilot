#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_8425799503163036340);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_1060598598347000947);
void car_H_mod_fun(double *state, double *out_6159477585721263829);
void car_f_fun(double *state, double dt, double *out_6987594085370764224);
void car_F_fun(double *state, double dt, double *out_827559455996124927);
void car_h_25(double *state, double *unused, double *out_3197080042646171698);
void car_H_25(double *state, double *unused, double *out_1255785760536598989);
void car_h_24(double *state, double *unused, double *out_8328809515394192770);
void car_H_24(double *state, double *unused, double *out_6124600625564305841);
void car_h_30(double *state, double *unused, double *out_2436172187915825920);
void car_H_30(double *state, double *unused, double *out_5783482090664207187);
void car_h_26(double *state, double *unused, double *out_2630245330802516803);
void car_H_26(double *state, double *unused, double *out_4997289079410655213);
void car_h_27(double *state, double *unused, double *out_443427195177377620);
void car_H_27(double *state, double *unused, double *out_7958245402464632098);
void car_h_29(double *state, double *unused, double *out_7437845455576671565);
void car_H_29(double *state, double *unused, double *out_5273250746349815003);
void car_h_28(double *state, double *unused, double *out_4782480020657947327);
void car_H_28(double *state, double *unused, double *out_3309620474784488752);
void car_h_31(double *state, double *unused, double *out_9082549991092245615);
void car_H_31(double *state, double *unused, double *out_5623497181644006689);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}