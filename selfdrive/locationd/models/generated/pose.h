#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_5397884239590422545);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_8102569608755706920);
void pose_H_mod_fun(double *state, double *out_279159963363108110);
void pose_f_fun(double *state, double dt, double *out_1078812380985854022);
void pose_F_fun(double *state, double dt, double *out_8274782158732281562);
void pose_h_4(double *state, double *unused, double *out_7358073850133705694);
void pose_H_4(double *state, double *unused, double *out_3553382042154057363);
void pose_h_10(double *state, double *unused, double *out_7853407127541223364);
void pose_H_10(double *state, double *unused, double *out_1060674215931280275);
void pose_h_13(double *state, double *unused, double *out_4441722875461132333);
void pose_H_13(double *state, double *unused, double *out_341108216821724562);
void pose_h_14(double *state, double *unused, double *out_6317482065898180081);
void pose_H_14(double *state, double *unused, double *out_409858814185427166);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}