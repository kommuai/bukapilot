#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_2307298772650984098);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_5156356982918876495);
void pose_H_mod_fun(double *state, double *out_2859659359942202070);
void pose_f_fun(double *state, double dt, double *out_7494063659846426283);
void pose_F_fun(double *state, double dt, double *out_1014315398311785887);
void pose_h_4(double *state, double *unused, double *out_2141398123227733795);
void pose_H_4(double *state, double *unused, double *out_6642723047709528204);
void pose_h_10(double *state, double *unused, double *out_4273477468477953123);
void pose_H_10(double *state, double *unused, double *out_4148037404912506643);
void pose_h_13(double *state, double *unused, double *out_4245967516758103093);
void pose_H_13(double *state, double *unused, double *out_8591747200667690611);
void pose_h_14(double *state, double *unused, double *out_6095961114938865472);
void pose_H_14(double *state, double *unused, double *out_7840780169660538883);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}