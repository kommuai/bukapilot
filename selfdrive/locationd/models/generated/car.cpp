#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double mass;

void set_mass(double x){ mass = x;}

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_8425799503163036340) {
   out_8425799503163036340[0] = delta_x[0] + nom_x[0];
   out_8425799503163036340[1] = delta_x[1] + nom_x[1];
   out_8425799503163036340[2] = delta_x[2] + nom_x[2];
   out_8425799503163036340[3] = delta_x[3] + nom_x[3];
   out_8425799503163036340[4] = delta_x[4] + nom_x[4];
   out_8425799503163036340[5] = delta_x[5] + nom_x[5];
   out_8425799503163036340[6] = delta_x[6] + nom_x[6];
   out_8425799503163036340[7] = delta_x[7] + nom_x[7];
   out_8425799503163036340[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_1060598598347000947) {
   out_1060598598347000947[0] = -nom_x[0] + true_x[0];
   out_1060598598347000947[1] = -nom_x[1] + true_x[1];
   out_1060598598347000947[2] = -nom_x[2] + true_x[2];
   out_1060598598347000947[3] = -nom_x[3] + true_x[3];
   out_1060598598347000947[4] = -nom_x[4] + true_x[4];
   out_1060598598347000947[5] = -nom_x[5] + true_x[5];
   out_1060598598347000947[6] = -nom_x[6] + true_x[6];
   out_1060598598347000947[7] = -nom_x[7] + true_x[7];
   out_1060598598347000947[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_6159477585721263829) {
   out_6159477585721263829[0] = 1.0;
   out_6159477585721263829[1] = 0.0;
   out_6159477585721263829[2] = 0.0;
   out_6159477585721263829[3] = 0.0;
   out_6159477585721263829[4] = 0.0;
   out_6159477585721263829[5] = 0.0;
   out_6159477585721263829[6] = 0.0;
   out_6159477585721263829[7] = 0.0;
   out_6159477585721263829[8] = 0.0;
   out_6159477585721263829[9] = 0.0;
   out_6159477585721263829[10] = 1.0;
   out_6159477585721263829[11] = 0.0;
   out_6159477585721263829[12] = 0.0;
   out_6159477585721263829[13] = 0.0;
   out_6159477585721263829[14] = 0.0;
   out_6159477585721263829[15] = 0.0;
   out_6159477585721263829[16] = 0.0;
   out_6159477585721263829[17] = 0.0;
   out_6159477585721263829[18] = 0.0;
   out_6159477585721263829[19] = 0.0;
   out_6159477585721263829[20] = 1.0;
   out_6159477585721263829[21] = 0.0;
   out_6159477585721263829[22] = 0.0;
   out_6159477585721263829[23] = 0.0;
   out_6159477585721263829[24] = 0.0;
   out_6159477585721263829[25] = 0.0;
   out_6159477585721263829[26] = 0.0;
   out_6159477585721263829[27] = 0.0;
   out_6159477585721263829[28] = 0.0;
   out_6159477585721263829[29] = 0.0;
   out_6159477585721263829[30] = 1.0;
   out_6159477585721263829[31] = 0.0;
   out_6159477585721263829[32] = 0.0;
   out_6159477585721263829[33] = 0.0;
   out_6159477585721263829[34] = 0.0;
   out_6159477585721263829[35] = 0.0;
   out_6159477585721263829[36] = 0.0;
   out_6159477585721263829[37] = 0.0;
   out_6159477585721263829[38] = 0.0;
   out_6159477585721263829[39] = 0.0;
   out_6159477585721263829[40] = 1.0;
   out_6159477585721263829[41] = 0.0;
   out_6159477585721263829[42] = 0.0;
   out_6159477585721263829[43] = 0.0;
   out_6159477585721263829[44] = 0.0;
   out_6159477585721263829[45] = 0.0;
   out_6159477585721263829[46] = 0.0;
   out_6159477585721263829[47] = 0.0;
   out_6159477585721263829[48] = 0.0;
   out_6159477585721263829[49] = 0.0;
   out_6159477585721263829[50] = 1.0;
   out_6159477585721263829[51] = 0.0;
   out_6159477585721263829[52] = 0.0;
   out_6159477585721263829[53] = 0.0;
   out_6159477585721263829[54] = 0.0;
   out_6159477585721263829[55] = 0.0;
   out_6159477585721263829[56] = 0.0;
   out_6159477585721263829[57] = 0.0;
   out_6159477585721263829[58] = 0.0;
   out_6159477585721263829[59] = 0.0;
   out_6159477585721263829[60] = 1.0;
   out_6159477585721263829[61] = 0.0;
   out_6159477585721263829[62] = 0.0;
   out_6159477585721263829[63] = 0.0;
   out_6159477585721263829[64] = 0.0;
   out_6159477585721263829[65] = 0.0;
   out_6159477585721263829[66] = 0.0;
   out_6159477585721263829[67] = 0.0;
   out_6159477585721263829[68] = 0.0;
   out_6159477585721263829[69] = 0.0;
   out_6159477585721263829[70] = 1.0;
   out_6159477585721263829[71] = 0.0;
   out_6159477585721263829[72] = 0.0;
   out_6159477585721263829[73] = 0.0;
   out_6159477585721263829[74] = 0.0;
   out_6159477585721263829[75] = 0.0;
   out_6159477585721263829[76] = 0.0;
   out_6159477585721263829[77] = 0.0;
   out_6159477585721263829[78] = 0.0;
   out_6159477585721263829[79] = 0.0;
   out_6159477585721263829[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_6987594085370764224) {
   out_6987594085370764224[0] = state[0];
   out_6987594085370764224[1] = state[1];
   out_6987594085370764224[2] = state[2];
   out_6987594085370764224[3] = state[3];
   out_6987594085370764224[4] = state[4];
   out_6987594085370764224[5] = dt*((-state[4] + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(mass*state[4]))*state[6] - 9.8100000000000005*state[8] + stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(mass*state[1]) + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/(mass*state[4])) + state[5];
   out_6987594085370764224[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_6987594085370764224[7] = state[7];
   out_6987594085370764224[8] = state[8];
}
void F_fun(double *state, double dt, double *out_827559455996124927) {
   out_827559455996124927[0] = 1;
   out_827559455996124927[1] = 0;
   out_827559455996124927[2] = 0;
   out_827559455996124927[3] = 0;
   out_827559455996124927[4] = 0;
   out_827559455996124927[5] = 0;
   out_827559455996124927[6] = 0;
   out_827559455996124927[7] = 0;
   out_827559455996124927[8] = 0;
   out_827559455996124927[9] = 0;
   out_827559455996124927[10] = 1;
   out_827559455996124927[11] = 0;
   out_827559455996124927[12] = 0;
   out_827559455996124927[13] = 0;
   out_827559455996124927[14] = 0;
   out_827559455996124927[15] = 0;
   out_827559455996124927[16] = 0;
   out_827559455996124927[17] = 0;
   out_827559455996124927[18] = 0;
   out_827559455996124927[19] = 0;
   out_827559455996124927[20] = 1;
   out_827559455996124927[21] = 0;
   out_827559455996124927[22] = 0;
   out_827559455996124927[23] = 0;
   out_827559455996124927[24] = 0;
   out_827559455996124927[25] = 0;
   out_827559455996124927[26] = 0;
   out_827559455996124927[27] = 0;
   out_827559455996124927[28] = 0;
   out_827559455996124927[29] = 0;
   out_827559455996124927[30] = 1;
   out_827559455996124927[31] = 0;
   out_827559455996124927[32] = 0;
   out_827559455996124927[33] = 0;
   out_827559455996124927[34] = 0;
   out_827559455996124927[35] = 0;
   out_827559455996124927[36] = 0;
   out_827559455996124927[37] = 0;
   out_827559455996124927[38] = 0;
   out_827559455996124927[39] = 0;
   out_827559455996124927[40] = 1;
   out_827559455996124927[41] = 0;
   out_827559455996124927[42] = 0;
   out_827559455996124927[43] = 0;
   out_827559455996124927[44] = 0;
   out_827559455996124927[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/(mass*state[1]) + (-stiffness_front - stiffness_rear)*state[5]/(mass*state[4]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/(mass*state[4]));
   out_827559455996124927[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(mass*pow(state[1], 2));
   out_827559455996124927[47] = -dt*stiffness_front*state[0]/(mass*state[1]);
   out_827559455996124927[48] = -dt*stiffness_front*state[0]/(mass*state[1]);
   out_827559455996124927[49] = dt*((-1 - (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(mass*pow(state[4], 2)))*state[6] - (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/(mass*pow(state[4], 2)));
   out_827559455996124927[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/(mass*state[4]) + 1;
   out_827559455996124927[51] = dt*(-state[4] + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(mass*state[4]));
   out_827559455996124927[52] = dt*stiffness_front*state[0]/(mass*state[1]);
   out_827559455996124927[53] = -9.8100000000000005*dt;
   out_827559455996124927[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_827559455996124927[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_827559455996124927[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_827559455996124927[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_827559455996124927[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_827559455996124927[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_827559455996124927[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_827559455996124927[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_827559455996124927[62] = 0;
   out_827559455996124927[63] = 0;
   out_827559455996124927[64] = 0;
   out_827559455996124927[65] = 0;
   out_827559455996124927[66] = 0;
   out_827559455996124927[67] = 0;
   out_827559455996124927[68] = 0;
   out_827559455996124927[69] = 0;
   out_827559455996124927[70] = 1;
   out_827559455996124927[71] = 0;
   out_827559455996124927[72] = 0;
   out_827559455996124927[73] = 0;
   out_827559455996124927[74] = 0;
   out_827559455996124927[75] = 0;
   out_827559455996124927[76] = 0;
   out_827559455996124927[77] = 0;
   out_827559455996124927[78] = 0;
   out_827559455996124927[79] = 0;
   out_827559455996124927[80] = 1;
}
void h_25(double *state, double *unused, double *out_3197080042646171698) {
   out_3197080042646171698[0] = state[6];
}
void H_25(double *state, double *unused, double *out_1255785760536598989) {
   out_1255785760536598989[0] = 0;
   out_1255785760536598989[1] = 0;
   out_1255785760536598989[2] = 0;
   out_1255785760536598989[3] = 0;
   out_1255785760536598989[4] = 0;
   out_1255785760536598989[5] = 0;
   out_1255785760536598989[6] = 1;
   out_1255785760536598989[7] = 0;
   out_1255785760536598989[8] = 0;
}
void h_24(double *state, double *unused, double *out_8328809515394192770) {
   out_8328809515394192770[0] = state[4];
   out_8328809515394192770[1] = state[5];
}
void H_24(double *state, double *unused, double *out_6124600625564305841) {
   out_6124600625564305841[0] = 0;
   out_6124600625564305841[1] = 0;
   out_6124600625564305841[2] = 0;
   out_6124600625564305841[3] = 0;
   out_6124600625564305841[4] = 1;
   out_6124600625564305841[5] = 0;
   out_6124600625564305841[6] = 0;
   out_6124600625564305841[7] = 0;
   out_6124600625564305841[8] = 0;
   out_6124600625564305841[9] = 0;
   out_6124600625564305841[10] = 0;
   out_6124600625564305841[11] = 0;
   out_6124600625564305841[12] = 0;
   out_6124600625564305841[13] = 0;
   out_6124600625564305841[14] = 1;
   out_6124600625564305841[15] = 0;
   out_6124600625564305841[16] = 0;
   out_6124600625564305841[17] = 0;
}
void h_30(double *state, double *unused, double *out_2436172187915825920) {
   out_2436172187915825920[0] = state[4];
}
void H_30(double *state, double *unused, double *out_5783482090664207187) {
   out_5783482090664207187[0] = 0;
   out_5783482090664207187[1] = 0;
   out_5783482090664207187[2] = 0;
   out_5783482090664207187[3] = 0;
   out_5783482090664207187[4] = 1;
   out_5783482090664207187[5] = 0;
   out_5783482090664207187[6] = 0;
   out_5783482090664207187[7] = 0;
   out_5783482090664207187[8] = 0;
}
void h_26(double *state, double *unused, double *out_2630245330802516803) {
   out_2630245330802516803[0] = state[7];
}
void H_26(double *state, double *unused, double *out_4997289079410655213) {
   out_4997289079410655213[0] = 0;
   out_4997289079410655213[1] = 0;
   out_4997289079410655213[2] = 0;
   out_4997289079410655213[3] = 0;
   out_4997289079410655213[4] = 0;
   out_4997289079410655213[5] = 0;
   out_4997289079410655213[6] = 0;
   out_4997289079410655213[7] = 1;
   out_4997289079410655213[8] = 0;
}
void h_27(double *state, double *unused, double *out_443427195177377620) {
   out_443427195177377620[0] = state[3];
}
void H_27(double *state, double *unused, double *out_7958245402464632098) {
   out_7958245402464632098[0] = 0;
   out_7958245402464632098[1] = 0;
   out_7958245402464632098[2] = 0;
   out_7958245402464632098[3] = 1;
   out_7958245402464632098[4] = 0;
   out_7958245402464632098[5] = 0;
   out_7958245402464632098[6] = 0;
   out_7958245402464632098[7] = 0;
   out_7958245402464632098[8] = 0;
}
void h_29(double *state, double *unused, double *out_7437845455576671565) {
   out_7437845455576671565[0] = state[1];
}
void H_29(double *state, double *unused, double *out_5273250746349815003) {
   out_5273250746349815003[0] = 0;
   out_5273250746349815003[1] = 1;
   out_5273250746349815003[2] = 0;
   out_5273250746349815003[3] = 0;
   out_5273250746349815003[4] = 0;
   out_5273250746349815003[5] = 0;
   out_5273250746349815003[6] = 0;
   out_5273250746349815003[7] = 0;
   out_5273250746349815003[8] = 0;
}
void h_28(double *state, double *unused, double *out_4782480020657947327) {
   out_4782480020657947327[0] = state[0];
}
void H_28(double *state, double *unused, double *out_3309620474784488752) {
   out_3309620474784488752[0] = 1;
   out_3309620474784488752[1] = 0;
   out_3309620474784488752[2] = 0;
   out_3309620474784488752[3] = 0;
   out_3309620474784488752[4] = 0;
   out_3309620474784488752[5] = 0;
   out_3309620474784488752[6] = 0;
   out_3309620474784488752[7] = 0;
   out_3309620474784488752[8] = 0;
}
void h_31(double *state, double *unused, double *out_9082549991092245615) {
   out_9082549991092245615[0] = state[8];
}
void H_31(double *state, double *unused, double *out_5623497181644006689) {
   out_5623497181644006689[0] = 0;
   out_5623497181644006689[1] = 0;
   out_5623497181644006689[2] = 0;
   out_5623497181644006689[3] = 0;
   out_5623497181644006689[4] = 0;
   out_5623497181644006689[5] = 0;
   out_5623497181644006689[6] = 0;
   out_5623497181644006689[7] = 0;
   out_5623497181644006689[8] = 1;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_8425799503163036340) {
  err_fun(nom_x, delta_x, out_8425799503163036340);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_1060598598347000947) {
  inv_err_fun(nom_x, true_x, out_1060598598347000947);
}
void car_H_mod_fun(double *state, double *out_6159477585721263829) {
  H_mod_fun(state, out_6159477585721263829);
}
void car_f_fun(double *state, double dt, double *out_6987594085370764224) {
  f_fun(state,  dt, out_6987594085370764224);
}
void car_F_fun(double *state, double dt, double *out_827559455996124927) {
  F_fun(state,  dt, out_827559455996124927);
}
void car_h_25(double *state, double *unused, double *out_3197080042646171698) {
  h_25(state, unused, out_3197080042646171698);
}
void car_H_25(double *state, double *unused, double *out_1255785760536598989) {
  H_25(state, unused, out_1255785760536598989);
}
void car_h_24(double *state, double *unused, double *out_8328809515394192770) {
  h_24(state, unused, out_8328809515394192770);
}
void car_H_24(double *state, double *unused, double *out_6124600625564305841) {
  H_24(state, unused, out_6124600625564305841);
}
void car_h_30(double *state, double *unused, double *out_2436172187915825920) {
  h_30(state, unused, out_2436172187915825920);
}
void car_H_30(double *state, double *unused, double *out_5783482090664207187) {
  H_30(state, unused, out_5783482090664207187);
}
void car_h_26(double *state, double *unused, double *out_2630245330802516803) {
  h_26(state, unused, out_2630245330802516803);
}
void car_H_26(double *state, double *unused, double *out_4997289079410655213) {
  H_26(state, unused, out_4997289079410655213);
}
void car_h_27(double *state, double *unused, double *out_443427195177377620) {
  h_27(state, unused, out_443427195177377620);
}
void car_H_27(double *state, double *unused, double *out_7958245402464632098) {
  H_27(state, unused, out_7958245402464632098);
}
void car_h_29(double *state, double *unused, double *out_7437845455576671565) {
  h_29(state, unused, out_7437845455576671565);
}
void car_H_29(double *state, double *unused, double *out_5273250746349815003) {
  H_29(state, unused, out_5273250746349815003);
}
void car_h_28(double *state, double *unused, double *out_4782480020657947327) {
  h_28(state, unused, out_4782480020657947327);
}
void car_H_28(double *state, double *unused, double *out_3309620474784488752) {
  H_28(state, unused, out_3309620474784488752);
}
void car_h_31(double *state, double *unused, double *out_9082549991092245615) {
  h_31(state, unused, out_9082549991092245615);
}
void car_H_31(double *state, double *unused, double *out_5623497181644006689) {
  H_31(state, unused, out_5623497181644006689);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_mass(double x) {
  set_mass(x);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "mass", car_set_mass },
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
