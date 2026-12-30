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
void car_err_fun(double *nom_x, double *delta_x, double *out_2917188694580813189);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_1628300146848195421);
void car_H_mod_fun(double *state, double *out_2501333156659444509);
void car_f_fun(double *state, double dt, double *out_8072947722262070510);
void car_F_fun(double *state, double dt, double *out_2026760088814641257);
void car_h_25(double *state, double *unused, double *out_2069905211282804713);
void car_H_25(double *state, double *unused, double *out_5050030574175709028);
void car_h_24(double *state, double *unused, double *out_2520108750639819134);
void car_H_24(double *state, double *unused, double *out_4579573092132370304);
void car_h_30(double *state, double *unused, double *out_8840740437633155649);
void car_H_30(double *state, double *unused, double *out_4920691627032468958);
void car_h_26(double *state, double *unused, double *out_7672996636557013912);
void car_H_26(double *state, double *unused, double *out_1308527255301652804);
void car_h_27(double *state, double *unused, double *out_3760353046018485673);
void car_H_27(double *state, double *unused, double *out_2745928315232044047);
void car_h_29(double *state, double *unused, double *out_7858656344297857537);
void car_H_29(double *state, double *unused, double *out_5430922971346861142);
void car_h_28(double *state, double *unused, double *out_1241320221642359972);
void car_H_28(double *state, double *unused, double *out_348523954277330568);
void car_h_31(double *state, double *unused, double *out_3175362377951229949);
void car_H_31(double *state, double *unused, double *out_5080676536052669456);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}