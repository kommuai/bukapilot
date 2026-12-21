#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_5397884239590422545) {
   out_5397884239590422545[0] = delta_x[0] + nom_x[0];
   out_5397884239590422545[1] = delta_x[1] + nom_x[1];
   out_5397884239590422545[2] = delta_x[2] + nom_x[2];
   out_5397884239590422545[3] = delta_x[3] + nom_x[3];
   out_5397884239590422545[4] = delta_x[4] + nom_x[4];
   out_5397884239590422545[5] = delta_x[5] + nom_x[5];
   out_5397884239590422545[6] = delta_x[6] + nom_x[6];
   out_5397884239590422545[7] = delta_x[7] + nom_x[7];
   out_5397884239590422545[8] = delta_x[8] + nom_x[8];
   out_5397884239590422545[9] = delta_x[9] + nom_x[9];
   out_5397884239590422545[10] = delta_x[10] + nom_x[10];
   out_5397884239590422545[11] = delta_x[11] + nom_x[11];
   out_5397884239590422545[12] = delta_x[12] + nom_x[12];
   out_5397884239590422545[13] = delta_x[13] + nom_x[13];
   out_5397884239590422545[14] = delta_x[14] + nom_x[14];
   out_5397884239590422545[15] = delta_x[15] + nom_x[15];
   out_5397884239590422545[16] = delta_x[16] + nom_x[16];
   out_5397884239590422545[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_8102569608755706920) {
   out_8102569608755706920[0] = -nom_x[0] + true_x[0];
   out_8102569608755706920[1] = -nom_x[1] + true_x[1];
   out_8102569608755706920[2] = -nom_x[2] + true_x[2];
   out_8102569608755706920[3] = -nom_x[3] + true_x[3];
   out_8102569608755706920[4] = -nom_x[4] + true_x[4];
   out_8102569608755706920[5] = -nom_x[5] + true_x[5];
   out_8102569608755706920[6] = -nom_x[6] + true_x[6];
   out_8102569608755706920[7] = -nom_x[7] + true_x[7];
   out_8102569608755706920[8] = -nom_x[8] + true_x[8];
   out_8102569608755706920[9] = -nom_x[9] + true_x[9];
   out_8102569608755706920[10] = -nom_x[10] + true_x[10];
   out_8102569608755706920[11] = -nom_x[11] + true_x[11];
   out_8102569608755706920[12] = -nom_x[12] + true_x[12];
   out_8102569608755706920[13] = -nom_x[13] + true_x[13];
   out_8102569608755706920[14] = -nom_x[14] + true_x[14];
   out_8102569608755706920[15] = -nom_x[15] + true_x[15];
   out_8102569608755706920[16] = -nom_x[16] + true_x[16];
   out_8102569608755706920[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_279159963363108110) {
   out_279159963363108110[0] = 1.0;
   out_279159963363108110[1] = 0.0;
   out_279159963363108110[2] = 0.0;
   out_279159963363108110[3] = 0.0;
   out_279159963363108110[4] = 0.0;
   out_279159963363108110[5] = 0.0;
   out_279159963363108110[6] = 0.0;
   out_279159963363108110[7] = 0.0;
   out_279159963363108110[8] = 0.0;
   out_279159963363108110[9] = 0.0;
   out_279159963363108110[10] = 0.0;
   out_279159963363108110[11] = 0.0;
   out_279159963363108110[12] = 0.0;
   out_279159963363108110[13] = 0.0;
   out_279159963363108110[14] = 0.0;
   out_279159963363108110[15] = 0.0;
   out_279159963363108110[16] = 0.0;
   out_279159963363108110[17] = 0.0;
   out_279159963363108110[18] = 0.0;
   out_279159963363108110[19] = 1.0;
   out_279159963363108110[20] = 0.0;
   out_279159963363108110[21] = 0.0;
   out_279159963363108110[22] = 0.0;
   out_279159963363108110[23] = 0.0;
   out_279159963363108110[24] = 0.0;
   out_279159963363108110[25] = 0.0;
   out_279159963363108110[26] = 0.0;
   out_279159963363108110[27] = 0.0;
   out_279159963363108110[28] = 0.0;
   out_279159963363108110[29] = 0.0;
   out_279159963363108110[30] = 0.0;
   out_279159963363108110[31] = 0.0;
   out_279159963363108110[32] = 0.0;
   out_279159963363108110[33] = 0.0;
   out_279159963363108110[34] = 0.0;
   out_279159963363108110[35] = 0.0;
   out_279159963363108110[36] = 0.0;
   out_279159963363108110[37] = 0.0;
   out_279159963363108110[38] = 1.0;
   out_279159963363108110[39] = 0.0;
   out_279159963363108110[40] = 0.0;
   out_279159963363108110[41] = 0.0;
   out_279159963363108110[42] = 0.0;
   out_279159963363108110[43] = 0.0;
   out_279159963363108110[44] = 0.0;
   out_279159963363108110[45] = 0.0;
   out_279159963363108110[46] = 0.0;
   out_279159963363108110[47] = 0.0;
   out_279159963363108110[48] = 0.0;
   out_279159963363108110[49] = 0.0;
   out_279159963363108110[50] = 0.0;
   out_279159963363108110[51] = 0.0;
   out_279159963363108110[52] = 0.0;
   out_279159963363108110[53] = 0.0;
   out_279159963363108110[54] = 0.0;
   out_279159963363108110[55] = 0.0;
   out_279159963363108110[56] = 0.0;
   out_279159963363108110[57] = 1.0;
   out_279159963363108110[58] = 0.0;
   out_279159963363108110[59] = 0.0;
   out_279159963363108110[60] = 0.0;
   out_279159963363108110[61] = 0.0;
   out_279159963363108110[62] = 0.0;
   out_279159963363108110[63] = 0.0;
   out_279159963363108110[64] = 0.0;
   out_279159963363108110[65] = 0.0;
   out_279159963363108110[66] = 0.0;
   out_279159963363108110[67] = 0.0;
   out_279159963363108110[68] = 0.0;
   out_279159963363108110[69] = 0.0;
   out_279159963363108110[70] = 0.0;
   out_279159963363108110[71] = 0.0;
   out_279159963363108110[72] = 0.0;
   out_279159963363108110[73] = 0.0;
   out_279159963363108110[74] = 0.0;
   out_279159963363108110[75] = 0.0;
   out_279159963363108110[76] = 1.0;
   out_279159963363108110[77] = 0.0;
   out_279159963363108110[78] = 0.0;
   out_279159963363108110[79] = 0.0;
   out_279159963363108110[80] = 0.0;
   out_279159963363108110[81] = 0.0;
   out_279159963363108110[82] = 0.0;
   out_279159963363108110[83] = 0.0;
   out_279159963363108110[84] = 0.0;
   out_279159963363108110[85] = 0.0;
   out_279159963363108110[86] = 0.0;
   out_279159963363108110[87] = 0.0;
   out_279159963363108110[88] = 0.0;
   out_279159963363108110[89] = 0.0;
   out_279159963363108110[90] = 0.0;
   out_279159963363108110[91] = 0.0;
   out_279159963363108110[92] = 0.0;
   out_279159963363108110[93] = 0.0;
   out_279159963363108110[94] = 0.0;
   out_279159963363108110[95] = 1.0;
   out_279159963363108110[96] = 0.0;
   out_279159963363108110[97] = 0.0;
   out_279159963363108110[98] = 0.0;
   out_279159963363108110[99] = 0.0;
   out_279159963363108110[100] = 0.0;
   out_279159963363108110[101] = 0.0;
   out_279159963363108110[102] = 0.0;
   out_279159963363108110[103] = 0.0;
   out_279159963363108110[104] = 0.0;
   out_279159963363108110[105] = 0.0;
   out_279159963363108110[106] = 0.0;
   out_279159963363108110[107] = 0.0;
   out_279159963363108110[108] = 0.0;
   out_279159963363108110[109] = 0.0;
   out_279159963363108110[110] = 0.0;
   out_279159963363108110[111] = 0.0;
   out_279159963363108110[112] = 0.0;
   out_279159963363108110[113] = 0.0;
   out_279159963363108110[114] = 1.0;
   out_279159963363108110[115] = 0.0;
   out_279159963363108110[116] = 0.0;
   out_279159963363108110[117] = 0.0;
   out_279159963363108110[118] = 0.0;
   out_279159963363108110[119] = 0.0;
   out_279159963363108110[120] = 0.0;
   out_279159963363108110[121] = 0.0;
   out_279159963363108110[122] = 0.0;
   out_279159963363108110[123] = 0.0;
   out_279159963363108110[124] = 0.0;
   out_279159963363108110[125] = 0.0;
   out_279159963363108110[126] = 0.0;
   out_279159963363108110[127] = 0.0;
   out_279159963363108110[128] = 0.0;
   out_279159963363108110[129] = 0.0;
   out_279159963363108110[130] = 0.0;
   out_279159963363108110[131] = 0.0;
   out_279159963363108110[132] = 0.0;
   out_279159963363108110[133] = 1.0;
   out_279159963363108110[134] = 0.0;
   out_279159963363108110[135] = 0.0;
   out_279159963363108110[136] = 0.0;
   out_279159963363108110[137] = 0.0;
   out_279159963363108110[138] = 0.0;
   out_279159963363108110[139] = 0.0;
   out_279159963363108110[140] = 0.0;
   out_279159963363108110[141] = 0.0;
   out_279159963363108110[142] = 0.0;
   out_279159963363108110[143] = 0.0;
   out_279159963363108110[144] = 0.0;
   out_279159963363108110[145] = 0.0;
   out_279159963363108110[146] = 0.0;
   out_279159963363108110[147] = 0.0;
   out_279159963363108110[148] = 0.0;
   out_279159963363108110[149] = 0.0;
   out_279159963363108110[150] = 0.0;
   out_279159963363108110[151] = 0.0;
   out_279159963363108110[152] = 1.0;
   out_279159963363108110[153] = 0.0;
   out_279159963363108110[154] = 0.0;
   out_279159963363108110[155] = 0.0;
   out_279159963363108110[156] = 0.0;
   out_279159963363108110[157] = 0.0;
   out_279159963363108110[158] = 0.0;
   out_279159963363108110[159] = 0.0;
   out_279159963363108110[160] = 0.0;
   out_279159963363108110[161] = 0.0;
   out_279159963363108110[162] = 0.0;
   out_279159963363108110[163] = 0.0;
   out_279159963363108110[164] = 0.0;
   out_279159963363108110[165] = 0.0;
   out_279159963363108110[166] = 0.0;
   out_279159963363108110[167] = 0.0;
   out_279159963363108110[168] = 0.0;
   out_279159963363108110[169] = 0.0;
   out_279159963363108110[170] = 0.0;
   out_279159963363108110[171] = 1.0;
   out_279159963363108110[172] = 0.0;
   out_279159963363108110[173] = 0.0;
   out_279159963363108110[174] = 0.0;
   out_279159963363108110[175] = 0.0;
   out_279159963363108110[176] = 0.0;
   out_279159963363108110[177] = 0.0;
   out_279159963363108110[178] = 0.0;
   out_279159963363108110[179] = 0.0;
   out_279159963363108110[180] = 0.0;
   out_279159963363108110[181] = 0.0;
   out_279159963363108110[182] = 0.0;
   out_279159963363108110[183] = 0.0;
   out_279159963363108110[184] = 0.0;
   out_279159963363108110[185] = 0.0;
   out_279159963363108110[186] = 0.0;
   out_279159963363108110[187] = 0.0;
   out_279159963363108110[188] = 0.0;
   out_279159963363108110[189] = 0.0;
   out_279159963363108110[190] = 1.0;
   out_279159963363108110[191] = 0.0;
   out_279159963363108110[192] = 0.0;
   out_279159963363108110[193] = 0.0;
   out_279159963363108110[194] = 0.0;
   out_279159963363108110[195] = 0.0;
   out_279159963363108110[196] = 0.0;
   out_279159963363108110[197] = 0.0;
   out_279159963363108110[198] = 0.0;
   out_279159963363108110[199] = 0.0;
   out_279159963363108110[200] = 0.0;
   out_279159963363108110[201] = 0.0;
   out_279159963363108110[202] = 0.0;
   out_279159963363108110[203] = 0.0;
   out_279159963363108110[204] = 0.0;
   out_279159963363108110[205] = 0.0;
   out_279159963363108110[206] = 0.0;
   out_279159963363108110[207] = 0.0;
   out_279159963363108110[208] = 0.0;
   out_279159963363108110[209] = 1.0;
   out_279159963363108110[210] = 0.0;
   out_279159963363108110[211] = 0.0;
   out_279159963363108110[212] = 0.0;
   out_279159963363108110[213] = 0.0;
   out_279159963363108110[214] = 0.0;
   out_279159963363108110[215] = 0.0;
   out_279159963363108110[216] = 0.0;
   out_279159963363108110[217] = 0.0;
   out_279159963363108110[218] = 0.0;
   out_279159963363108110[219] = 0.0;
   out_279159963363108110[220] = 0.0;
   out_279159963363108110[221] = 0.0;
   out_279159963363108110[222] = 0.0;
   out_279159963363108110[223] = 0.0;
   out_279159963363108110[224] = 0.0;
   out_279159963363108110[225] = 0.0;
   out_279159963363108110[226] = 0.0;
   out_279159963363108110[227] = 0.0;
   out_279159963363108110[228] = 1.0;
   out_279159963363108110[229] = 0.0;
   out_279159963363108110[230] = 0.0;
   out_279159963363108110[231] = 0.0;
   out_279159963363108110[232] = 0.0;
   out_279159963363108110[233] = 0.0;
   out_279159963363108110[234] = 0.0;
   out_279159963363108110[235] = 0.0;
   out_279159963363108110[236] = 0.0;
   out_279159963363108110[237] = 0.0;
   out_279159963363108110[238] = 0.0;
   out_279159963363108110[239] = 0.0;
   out_279159963363108110[240] = 0.0;
   out_279159963363108110[241] = 0.0;
   out_279159963363108110[242] = 0.0;
   out_279159963363108110[243] = 0.0;
   out_279159963363108110[244] = 0.0;
   out_279159963363108110[245] = 0.0;
   out_279159963363108110[246] = 0.0;
   out_279159963363108110[247] = 1.0;
   out_279159963363108110[248] = 0.0;
   out_279159963363108110[249] = 0.0;
   out_279159963363108110[250] = 0.0;
   out_279159963363108110[251] = 0.0;
   out_279159963363108110[252] = 0.0;
   out_279159963363108110[253] = 0.0;
   out_279159963363108110[254] = 0.0;
   out_279159963363108110[255] = 0.0;
   out_279159963363108110[256] = 0.0;
   out_279159963363108110[257] = 0.0;
   out_279159963363108110[258] = 0.0;
   out_279159963363108110[259] = 0.0;
   out_279159963363108110[260] = 0.0;
   out_279159963363108110[261] = 0.0;
   out_279159963363108110[262] = 0.0;
   out_279159963363108110[263] = 0.0;
   out_279159963363108110[264] = 0.0;
   out_279159963363108110[265] = 0.0;
   out_279159963363108110[266] = 1.0;
   out_279159963363108110[267] = 0.0;
   out_279159963363108110[268] = 0.0;
   out_279159963363108110[269] = 0.0;
   out_279159963363108110[270] = 0.0;
   out_279159963363108110[271] = 0.0;
   out_279159963363108110[272] = 0.0;
   out_279159963363108110[273] = 0.0;
   out_279159963363108110[274] = 0.0;
   out_279159963363108110[275] = 0.0;
   out_279159963363108110[276] = 0.0;
   out_279159963363108110[277] = 0.0;
   out_279159963363108110[278] = 0.0;
   out_279159963363108110[279] = 0.0;
   out_279159963363108110[280] = 0.0;
   out_279159963363108110[281] = 0.0;
   out_279159963363108110[282] = 0.0;
   out_279159963363108110[283] = 0.0;
   out_279159963363108110[284] = 0.0;
   out_279159963363108110[285] = 1.0;
   out_279159963363108110[286] = 0.0;
   out_279159963363108110[287] = 0.0;
   out_279159963363108110[288] = 0.0;
   out_279159963363108110[289] = 0.0;
   out_279159963363108110[290] = 0.0;
   out_279159963363108110[291] = 0.0;
   out_279159963363108110[292] = 0.0;
   out_279159963363108110[293] = 0.0;
   out_279159963363108110[294] = 0.0;
   out_279159963363108110[295] = 0.0;
   out_279159963363108110[296] = 0.0;
   out_279159963363108110[297] = 0.0;
   out_279159963363108110[298] = 0.0;
   out_279159963363108110[299] = 0.0;
   out_279159963363108110[300] = 0.0;
   out_279159963363108110[301] = 0.0;
   out_279159963363108110[302] = 0.0;
   out_279159963363108110[303] = 0.0;
   out_279159963363108110[304] = 1.0;
   out_279159963363108110[305] = 0.0;
   out_279159963363108110[306] = 0.0;
   out_279159963363108110[307] = 0.0;
   out_279159963363108110[308] = 0.0;
   out_279159963363108110[309] = 0.0;
   out_279159963363108110[310] = 0.0;
   out_279159963363108110[311] = 0.0;
   out_279159963363108110[312] = 0.0;
   out_279159963363108110[313] = 0.0;
   out_279159963363108110[314] = 0.0;
   out_279159963363108110[315] = 0.0;
   out_279159963363108110[316] = 0.0;
   out_279159963363108110[317] = 0.0;
   out_279159963363108110[318] = 0.0;
   out_279159963363108110[319] = 0.0;
   out_279159963363108110[320] = 0.0;
   out_279159963363108110[321] = 0.0;
   out_279159963363108110[322] = 0.0;
   out_279159963363108110[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1078812380985854022) {
   out_1078812380985854022[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1078812380985854022[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1078812380985854022[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1078812380985854022[3] = dt*state[12] + state[3];
   out_1078812380985854022[4] = dt*state[13] + state[4];
   out_1078812380985854022[5] = dt*state[14] + state[5];
   out_1078812380985854022[6] = state[6];
   out_1078812380985854022[7] = state[7];
   out_1078812380985854022[8] = state[8];
   out_1078812380985854022[9] = state[9];
   out_1078812380985854022[10] = state[10];
   out_1078812380985854022[11] = state[11];
   out_1078812380985854022[12] = state[12];
   out_1078812380985854022[13] = state[13];
   out_1078812380985854022[14] = state[14];
   out_1078812380985854022[15] = state[15];
   out_1078812380985854022[16] = state[16];
   out_1078812380985854022[17] = state[17];
}
void F_fun(double *state, double dt, double *out_8274782158732281562) {
   out_8274782158732281562[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8274782158732281562[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8274782158732281562[2] = 0;
   out_8274782158732281562[3] = 0;
   out_8274782158732281562[4] = 0;
   out_8274782158732281562[5] = 0;
   out_8274782158732281562[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8274782158732281562[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8274782158732281562[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8274782158732281562[9] = 0;
   out_8274782158732281562[10] = 0;
   out_8274782158732281562[11] = 0;
   out_8274782158732281562[12] = 0;
   out_8274782158732281562[13] = 0;
   out_8274782158732281562[14] = 0;
   out_8274782158732281562[15] = 0;
   out_8274782158732281562[16] = 0;
   out_8274782158732281562[17] = 0;
   out_8274782158732281562[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8274782158732281562[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8274782158732281562[20] = 0;
   out_8274782158732281562[21] = 0;
   out_8274782158732281562[22] = 0;
   out_8274782158732281562[23] = 0;
   out_8274782158732281562[24] = 0;
   out_8274782158732281562[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8274782158732281562[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8274782158732281562[27] = 0;
   out_8274782158732281562[28] = 0;
   out_8274782158732281562[29] = 0;
   out_8274782158732281562[30] = 0;
   out_8274782158732281562[31] = 0;
   out_8274782158732281562[32] = 0;
   out_8274782158732281562[33] = 0;
   out_8274782158732281562[34] = 0;
   out_8274782158732281562[35] = 0;
   out_8274782158732281562[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8274782158732281562[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8274782158732281562[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8274782158732281562[39] = 0;
   out_8274782158732281562[40] = 0;
   out_8274782158732281562[41] = 0;
   out_8274782158732281562[42] = 0;
   out_8274782158732281562[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8274782158732281562[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8274782158732281562[45] = 0;
   out_8274782158732281562[46] = 0;
   out_8274782158732281562[47] = 0;
   out_8274782158732281562[48] = 0;
   out_8274782158732281562[49] = 0;
   out_8274782158732281562[50] = 0;
   out_8274782158732281562[51] = 0;
   out_8274782158732281562[52] = 0;
   out_8274782158732281562[53] = 0;
   out_8274782158732281562[54] = 0;
   out_8274782158732281562[55] = 0;
   out_8274782158732281562[56] = 0;
   out_8274782158732281562[57] = 1;
   out_8274782158732281562[58] = 0;
   out_8274782158732281562[59] = 0;
   out_8274782158732281562[60] = 0;
   out_8274782158732281562[61] = 0;
   out_8274782158732281562[62] = 0;
   out_8274782158732281562[63] = 0;
   out_8274782158732281562[64] = 0;
   out_8274782158732281562[65] = 0;
   out_8274782158732281562[66] = dt;
   out_8274782158732281562[67] = 0;
   out_8274782158732281562[68] = 0;
   out_8274782158732281562[69] = 0;
   out_8274782158732281562[70] = 0;
   out_8274782158732281562[71] = 0;
   out_8274782158732281562[72] = 0;
   out_8274782158732281562[73] = 0;
   out_8274782158732281562[74] = 0;
   out_8274782158732281562[75] = 0;
   out_8274782158732281562[76] = 1;
   out_8274782158732281562[77] = 0;
   out_8274782158732281562[78] = 0;
   out_8274782158732281562[79] = 0;
   out_8274782158732281562[80] = 0;
   out_8274782158732281562[81] = 0;
   out_8274782158732281562[82] = 0;
   out_8274782158732281562[83] = 0;
   out_8274782158732281562[84] = 0;
   out_8274782158732281562[85] = dt;
   out_8274782158732281562[86] = 0;
   out_8274782158732281562[87] = 0;
   out_8274782158732281562[88] = 0;
   out_8274782158732281562[89] = 0;
   out_8274782158732281562[90] = 0;
   out_8274782158732281562[91] = 0;
   out_8274782158732281562[92] = 0;
   out_8274782158732281562[93] = 0;
   out_8274782158732281562[94] = 0;
   out_8274782158732281562[95] = 1;
   out_8274782158732281562[96] = 0;
   out_8274782158732281562[97] = 0;
   out_8274782158732281562[98] = 0;
   out_8274782158732281562[99] = 0;
   out_8274782158732281562[100] = 0;
   out_8274782158732281562[101] = 0;
   out_8274782158732281562[102] = 0;
   out_8274782158732281562[103] = 0;
   out_8274782158732281562[104] = dt;
   out_8274782158732281562[105] = 0;
   out_8274782158732281562[106] = 0;
   out_8274782158732281562[107] = 0;
   out_8274782158732281562[108] = 0;
   out_8274782158732281562[109] = 0;
   out_8274782158732281562[110] = 0;
   out_8274782158732281562[111] = 0;
   out_8274782158732281562[112] = 0;
   out_8274782158732281562[113] = 0;
   out_8274782158732281562[114] = 1;
   out_8274782158732281562[115] = 0;
   out_8274782158732281562[116] = 0;
   out_8274782158732281562[117] = 0;
   out_8274782158732281562[118] = 0;
   out_8274782158732281562[119] = 0;
   out_8274782158732281562[120] = 0;
   out_8274782158732281562[121] = 0;
   out_8274782158732281562[122] = 0;
   out_8274782158732281562[123] = 0;
   out_8274782158732281562[124] = 0;
   out_8274782158732281562[125] = 0;
   out_8274782158732281562[126] = 0;
   out_8274782158732281562[127] = 0;
   out_8274782158732281562[128] = 0;
   out_8274782158732281562[129] = 0;
   out_8274782158732281562[130] = 0;
   out_8274782158732281562[131] = 0;
   out_8274782158732281562[132] = 0;
   out_8274782158732281562[133] = 1;
   out_8274782158732281562[134] = 0;
   out_8274782158732281562[135] = 0;
   out_8274782158732281562[136] = 0;
   out_8274782158732281562[137] = 0;
   out_8274782158732281562[138] = 0;
   out_8274782158732281562[139] = 0;
   out_8274782158732281562[140] = 0;
   out_8274782158732281562[141] = 0;
   out_8274782158732281562[142] = 0;
   out_8274782158732281562[143] = 0;
   out_8274782158732281562[144] = 0;
   out_8274782158732281562[145] = 0;
   out_8274782158732281562[146] = 0;
   out_8274782158732281562[147] = 0;
   out_8274782158732281562[148] = 0;
   out_8274782158732281562[149] = 0;
   out_8274782158732281562[150] = 0;
   out_8274782158732281562[151] = 0;
   out_8274782158732281562[152] = 1;
   out_8274782158732281562[153] = 0;
   out_8274782158732281562[154] = 0;
   out_8274782158732281562[155] = 0;
   out_8274782158732281562[156] = 0;
   out_8274782158732281562[157] = 0;
   out_8274782158732281562[158] = 0;
   out_8274782158732281562[159] = 0;
   out_8274782158732281562[160] = 0;
   out_8274782158732281562[161] = 0;
   out_8274782158732281562[162] = 0;
   out_8274782158732281562[163] = 0;
   out_8274782158732281562[164] = 0;
   out_8274782158732281562[165] = 0;
   out_8274782158732281562[166] = 0;
   out_8274782158732281562[167] = 0;
   out_8274782158732281562[168] = 0;
   out_8274782158732281562[169] = 0;
   out_8274782158732281562[170] = 0;
   out_8274782158732281562[171] = 1;
   out_8274782158732281562[172] = 0;
   out_8274782158732281562[173] = 0;
   out_8274782158732281562[174] = 0;
   out_8274782158732281562[175] = 0;
   out_8274782158732281562[176] = 0;
   out_8274782158732281562[177] = 0;
   out_8274782158732281562[178] = 0;
   out_8274782158732281562[179] = 0;
   out_8274782158732281562[180] = 0;
   out_8274782158732281562[181] = 0;
   out_8274782158732281562[182] = 0;
   out_8274782158732281562[183] = 0;
   out_8274782158732281562[184] = 0;
   out_8274782158732281562[185] = 0;
   out_8274782158732281562[186] = 0;
   out_8274782158732281562[187] = 0;
   out_8274782158732281562[188] = 0;
   out_8274782158732281562[189] = 0;
   out_8274782158732281562[190] = 1;
   out_8274782158732281562[191] = 0;
   out_8274782158732281562[192] = 0;
   out_8274782158732281562[193] = 0;
   out_8274782158732281562[194] = 0;
   out_8274782158732281562[195] = 0;
   out_8274782158732281562[196] = 0;
   out_8274782158732281562[197] = 0;
   out_8274782158732281562[198] = 0;
   out_8274782158732281562[199] = 0;
   out_8274782158732281562[200] = 0;
   out_8274782158732281562[201] = 0;
   out_8274782158732281562[202] = 0;
   out_8274782158732281562[203] = 0;
   out_8274782158732281562[204] = 0;
   out_8274782158732281562[205] = 0;
   out_8274782158732281562[206] = 0;
   out_8274782158732281562[207] = 0;
   out_8274782158732281562[208] = 0;
   out_8274782158732281562[209] = 1;
   out_8274782158732281562[210] = 0;
   out_8274782158732281562[211] = 0;
   out_8274782158732281562[212] = 0;
   out_8274782158732281562[213] = 0;
   out_8274782158732281562[214] = 0;
   out_8274782158732281562[215] = 0;
   out_8274782158732281562[216] = 0;
   out_8274782158732281562[217] = 0;
   out_8274782158732281562[218] = 0;
   out_8274782158732281562[219] = 0;
   out_8274782158732281562[220] = 0;
   out_8274782158732281562[221] = 0;
   out_8274782158732281562[222] = 0;
   out_8274782158732281562[223] = 0;
   out_8274782158732281562[224] = 0;
   out_8274782158732281562[225] = 0;
   out_8274782158732281562[226] = 0;
   out_8274782158732281562[227] = 0;
   out_8274782158732281562[228] = 1;
   out_8274782158732281562[229] = 0;
   out_8274782158732281562[230] = 0;
   out_8274782158732281562[231] = 0;
   out_8274782158732281562[232] = 0;
   out_8274782158732281562[233] = 0;
   out_8274782158732281562[234] = 0;
   out_8274782158732281562[235] = 0;
   out_8274782158732281562[236] = 0;
   out_8274782158732281562[237] = 0;
   out_8274782158732281562[238] = 0;
   out_8274782158732281562[239] = 0;
   out_8274782158732281562[240] = 0;
   out_8274782158732281562[241] = 0;
   out_8274782158732281562[242] = 0;
   out_8274782158732281562[243] = 0;
   out_8274782158732281562[244] = 0;
   out_8274782158732281562[245] = 0;
   out_8274782158732281562[246] = 0;
   out_8274782158732281562[247] = 1;
   out_8274782158732281562[248] = 0;
   out_8274782158732281562[249] = 0;
   out_8274782158732281562[250] = 0;
   out_8274782158732281562[251] = 0;
   out_8274782158732281562[252] = 0;
   out_8274782158732281562[253] = 0;
   out_8274782158732281562[254] = 0;
   out_8274782158732281562[255] = 0;
   out_8274782158732281562[256] = 0;
   out_8274782158732281562[257] = 0;
   out_8274782158732281562[258] = 0;
   out_8274782158732281562[259] = 0;
   out_8274782158732281562[260] = 0;
   out_8274782158732281562[261] = 0;
   out_8274782158732281562[262] = 0;
   out_8274782158732281562[263] = 0;
   out_8274782158732281562[264] = 0;
   out_8274782158732281562[265] = 0;
   out_8274782158732281562[266] = 1;
   out_8274782158732281562[267] = 0;
   out_8274782158732281562[268] = 0;
   out_8274782158732281562[269] = 0;
   out_8274782158732281562[270] = 0;
   out_8274782158732281562[271] = 0;
   out_8274782158732281562[272] = 0;
   out_8274782158732281562[273] = 0;
   out_8274782158732281562[274] = 0;
   out_8274782158732281562[275] = 0;
   out_8274782158732281562[276] = 0;
   out_8274782158732281562[277] = 0;
   out_8274782158732281562[278] = 0;
   out_8274782158732281562[279] = 0;
   out_8274782158732281562[280] = 0;
   out_8274782158732281562[281] = 0;
   out_8274782158732281562[282] = 0;
   out_8274782158732281562[283] = 0;
   out_8274782158732281562[284] = 0;
   out_8274782158732281562[285] = 1;
   out_8274782158732281562[286] = 0;
   out_8274782158732281562[287] = 0;
   out_8274782158732281562[288] = 0;
   out_8274782158732281562[289] = 0;
   out_8274782158732281562[290] = 0;
   out_8274782158732281562[291] = 0;
   out_8274782158732281562[292] = 0;
   out_8274782158732281562[293] = 0;
   out_8274782158732281562[294] = 0;
   out_8274782158732281562[295] = 0;
   out_8274782158732281562[296] = 0;
   out_8274782158732281562[297] = 0;
   out_8274782158732281562[298] = 0;
   out_8274782158732281562[299] = 0;
   out_8274782158732281562[300] = 0;
   out_8274782158732281562[301] = 0;
   out_8274782158732281562[302] = 0;
   out_8274782158732281562[303] = 0;
   out_8274782158732281562[304] = 1;
   out_8274782158732281562[305] = 0;
   out_8274782158732281562[306] = 0;
   out_8274782158732281562[307] = 0;
   out_8274782158732281562[308] = 0;
   out_8274782158732281562[309] = 0;
   out_8274782158732281562[310] = 0;
   out_8274782158732281562[311] = 0;
   out_8274782158732281562[312] = 0;
   out_8274782158732281562[313] = 0;
   out_8274782158732281562[314] = 0;
   out_8274782158732281562[315] = 0;
   out_8274782158732281562[316] = 0;
   out_8274782158732281562[317] = 0;
   out_8274782158732281562[318] = 0;
   out_8274782158732281562[319] = 0;
   out_8274782158732281562[320] = 0;
   out_8274782158732281562[321] = 0;
   out_8274782158732281562[322] = 0;
   out_8274782158732281562[323] = 1;
}
void h_4(double *state, double *unused, double *out_7358073850133705694) {
   out_7358073850133705694[0] = state[6] + state[9];
   out_7358073850133705694[1] = state[7] + state[10];
   out_7358073850133705694[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_3553382042154057363) {
   out_3553382042154057363[0] = 0;
   out_3553382042154057363[1] = 0;
   out_3553382042154057363[2] = 0;
   out_3553382042154057363[3] = 0;
   out_3553382042154057363[4] = 0;
   out_3553382042154057363[5] = 0;
   out_3553382042154057363[6] = 1;
   out_3553382042154057363[7] = 0;
   out_3553382042154057363[8] = 0;
   out_3553382042154057363[9] = 1;
   out_3553382042154057363[10] = 0;
   out_3553382042154057363[11] = 0;
   out_3553382042154057363[12] = 0;
   out_3553382042154057363[13] = 0;
   out_3553382042154057363[14] = 0;
   out_3553382042154057363[15] = 0;
   out_3553382042154057363[16] = 0;
   out_3553382042154057363[17] = 0;
   out_3553382042154057363[18] = 0;
   out_3553382042154057363[19] = 0;
   out_3553382042154057363[20] = 0;
   out_3553382042154057363[21] = 0;
   out_3553382042154057363[22] = 0;
   out_3553382042154057363[23] = 0;
   out_3553382042154057363[24] = 0;
   out_3553382042154057363[25] = 1;
   out_3553382042154057363[26] = 0;
   out_3553382042154057363[27] = 0;
   out_3553382042154057363[28] = 1;
   out_3553382042154057363[29] = 0;
   out_3553382042154057363[30] = 0;
   out_3553382042154057363[31] = 0;
   out_3553382042154057363[32] = 0;
   out_3553382042154057363[33] = 0;
   out_3553382042154057363[34] = 0;
   out_3553382042154057363[35] = 0;
   out_3553382042154057363[36] = 0;
   out_3553382042154057363[37] = 0;
   out_3553382042154057363[38] = 0;
   out_3553382042154057363[39] = 0;
   out_3553382042154057363[40] = 0;
   out_3553382042154057363[41] = 0;
   out_3553382042154057363[42] = 0;
   out_3553382042154057363[43] = 0;
   out_3553382042154057363[44] = 1;
   out_3553382042154057363[45] = 0;
   out_3553382042154057363[46] = 0;
   out_3553382042154057363[47] = 1;
   out_3553382042154057363[48] = 0;
   out_3553382042154057363[49] = 0;
   out_3553382042154057363[50] = 0;
   out_3553382042154057363[51] = 0;
   out_3553382042154057363[52] = 0;
   out_3553382042154057363[53] = 0;
}
void h_10(double *state, double *unused, double *out_7853407127541223364) {
   out_7853407127541223364[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_7853407127541223364[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_7853407127541223364[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_1060674215931280275) {
   out_1060674215931280275[0] = 0;
   out_1060674215931280275[1] = 9.8100000000000005*cos(state[1]);
   out_1060674215931280275[2] = 0;
   out_1060674215931280275[3] = 0;
   out_1060674215931280275[4] = -state[8];
   out_1060674215931280275[5] = state[7];
   out_1060674215931280275[6] = 0;
   out_1060674215931280275[7] = state[5];
   out_1060674215931280275[8] = -state[4];
   out_1060674215931280275[9] = 0;
   out_1060674215931280275[10] = 0;
   out_1060674215931280275[11] = 0;
   out_1060674215931280275[12] = 1;
   out_1060674215931280275[13] = 0;
   out_1060674215931280275[14] = 0;
   out_1060674215931280275[15] = 1;
   out_1060674215931280275[16] = 0;
   out_1060674215931280275[17] = 0;
   out_1060674215931280275[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_1060674215931280275[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_1060674215931280275[20] = 0;
   out_1060674215931280275[21] = state[8];
   out_1060674215931280275[22] = 0;
   out_1060674215931280275[23] = -state[6];
   out_1060674215931280275[24] = -state[5];
   out_1060674215931280275[25] = 0;
   out_1060674215931280275[26] = state[3];
   out_1060674215931280275[27] = 0;
   out_1060674215931280275[28] = 0;
   out_1060674215931280275[29] = 0;
   out_1060674215931280275[30] = 0;
   out_1060674215931280275[31] = 1;
   out_1060674215931280275[32] = 0;
   out_1060674215931280275[33] = 0;
   out_1060674215931280275[34] = 1;
   out_1060674215931280275[35] = 0;
   out_1060674215931280275[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_1060674215931280275[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_1060674215931280275[38] = 0;
   out_1060674215931280275[39] = -state[7];
   out_1060674215931280275[40] = state[6];
   out_1060674215931280275[41] = 0;
   out_1060674215931280275[42] = state[4];
   out_1060674215931280275[43] = -state[3];
   out_1060674215931280275[44] = 0;
   out_1060674215931280275[45] = 0;
   out_1060674215931280275[46] = 0;
   out_1060674215931280275[47] = 0;
   out_1060674215931280275[48] = 0;
   out_1060674215931280275[49] = 0;
   out_1060674215931280275[50] = 1;
   out_1060674215931280275[51] = 0;
   out_1060674215931280275[52] = 0;
   out_1060674215931280275[53] = 1;
}
void h_13(double *state, double *unused, double *out_4441722875461132333) {
   out_4441722875461132333[0] = state[3];
   out_4441722875461132333[1] = state[4];
   out_4441722875461132333[2] = state[5];
}
void H_13(double *state, double *unused, double *out_341108216821724562) {
   out_341108216821724562[0] = 0;
   out_341108216821724562[1] = 0;
   out_341108216821724562[2] = 0;
   out_341108216821724562[3] = 1;
   out_341108216821724562[4] = 0;
   out_341108216821724562[5] = 0;
   out_341108216821724562[6] = 0;
   out_341108216821724562[7] = 0;
   out_341108216821724562[8] = 0;
   out_341108216821724562[9] = 0;
   out_341108216821724562[10] = 0;
   out_341108216821724562[11] = 0;
   out_341108216821724562[12] = 0;
   out_341108216821724562[13] = 0;
   out_341108216821724562[14] = 0;
   out_341108216821724562[15] = 0;
   out_341108216821724562[16] = 0;
   out_341108216821724562[17] = 0;
   out_341108216821724562[18] = 0;
   out_341108216821724562[19] = 0;
   out_341108216821724562[20] = 0;
   out_341108216821724562[21] = 0;
   out_341108216821724562[22] = 1;
   out_341108216821724562[23] = 0;
   out_341108216821724562[24] = 0;
   out_341108216821724562[25] = 0;
   out_341108216821724562[26] = 0;
   out_341108216821724562[27] = 0;
   out_341108216821724562[28] = 0;
   out_341108216821724562[29] = 0;
   out_341108216821724562[30] = 0;
   out_341108216821724562[31] = 0;
   out_341108216821724562[32] = 0;
   out_341108216821724562[33] = 0;
   out_341108216821724562[34] = 0;
   out_341108216821724562[35] = 0;
   out_341108216821724562[36] = 0;
   out_341108216821724562[37] = 0;
   out_341108216821724562[38] = 0;
   out_341108216821724562[39] = 0;
   out_341108216821724562[40] = 0;
   out_341108216821724562[41] = 1;
   out_341108216821724562[42] = 0;
   out_341108216821724562[43] = 0;
   out_341108216821724562[44] = 0;
   out_341108216821724562[45] = 0;
   out_341108216821724562[46] = 0;
   out_341108216821724562[47] = 0;
   out_341108216821724562[48] = 0;
   out_341108216821724562[49] = 0;
   out_341108216821724562[50] = 0;
   out_341108216821724562[51] = 0;
   out_341108216821724562[52] = 0;
   out_341108216821724562[53] = 0;
}
void h_14(double *state, double *unused, double *out_6317482065898180081) {
   out_6317482065898180081[0] = state[6];
   out_6317482065898180081[1] = state[7];
   out_6317482065898180081[2] = state[8];
}
void H_14(double *state, double *unused, double *out_409858814185427166) {
   out_409858814185427166[0] = 0;
   out_409858814185427166[1] = 0;
   out_409858814185427166[2] = 0;
   out_409858814185427166[3] = 0;
   out_409858814185427166[4] = 0;
   out_409858814185427166[5] = 0;
   out_409858814185427166[6] = 1;
   out_409858814185427166[7] = 0;
   out_409858814185427166[8] = 0;
   out_409858814185427166[9] = 0;
   out_409858814185427166[10] = 0;
   out_409858814185427166[11] = 0;
   out_409858814185427166[12] = 0;
   out_409858814185427166[13] = 0;
   out_409858814185427166[14] = 0;
   out_409858814185427166[15] = 0;
   out_409858814185427166[16] = 0;
   out_409858814185427166[17] = 0;
   out_409858814185427166[18] = 0;
   out_409858814185427166[19] = 0;
   out_409858814185427166[20] = 0;
   out_409858814185427166[21] = 0;
   out_409858814185427166[22] = 0;
   out_409858814185427166[23] = 0;
   out_409858814185427166[24] = 0;
   out_409858814185427166[25] = 1;
   out_409858814185427166[26] = 0;
   out_409858814185427166[27] = 0;
   out_409858814185427166[28] = 0;
   out_409858814185427166[29] = 0;
   out_409858814185427166[30] = 0;
   out_409858814185427166[31] = 0;
   out_409858814185427166[32] = 0;
   out_409858814185427166[33] = 0;
   out_409858814185427166[34] = 0;
   out_409858814185427166[35] = 0;
   out_409858814185427166[36] = 0;
   out_409858814185427166[37] = 0;
   out_409858814185427166[38] = 0;
   out_409858814185427166[39] = 0;
   out_409858814185427166[40] = 0;
   out_409858814185427166[41] = 0;
   out_409858814185427166[42] = 0;
   out_409858814185427166[43] = 0;
   out_409858814185427166[44] = 1;
   out_409858814185427166[45] = 0;
   out_409858814185427166[46] = 0;
   out_409858814185427166[47] = 0;
   out_409858814185427166[48] = 0;
   out_409858814185427166[49] = 0;
   out_409858814185427166[50] = 0;
   out_409858814185427166[51] = 0;
   out_409858814185427166[52] = 0;
   out_409858814185427166[53] = 0;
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

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_5397884239590422545) {
  err_fun(nom_x, delta_x, out_5397884239590422545);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_8102569608755706920) {
  inv_err_fun(nom_x, true_x, out_8102569608755706920);
}
void pose_H_mod_fun(double *state, double *out_279159963363108110) {
  H_mod_fun(state, out_279159963363108110);
}
void pose_f_fun(double *state, double dt, double *out_1078812380985854022) {
  f_fun(state,  dt, out_1078812380985854022);
}
void pose_F_fun(double *state, double dt, double *out_8274782158732281562) {
  F_fun(state,  dt, out_8274782158732281562);
}
void pose_h_4(double *state, double *unused, double *out_7358073850133705694) {
  h_4(state, unused, out_7358073850133705694);
}
void pose_H_4(double *state, double *unused, double *out_3553382042154057363) {
  H_4(state, unused, out_3553382042154057363);
}
void pose_h_10(double *state, double *unused, double *out_7853407127541223364) {
  h_10(state, unused, out_7853407127541223364);
}
void pose_H_10(double *state, double *unused, double *out_1060674215931280275) {
  H_10(state, unused, out_1060674215931280275);
}
void pose_h_13(double *state, double *unused, double *out_4441722875461132333) {
  h_13(state, unused, out_4441722875461132333);
}
void pose_H_13(double *state, double *unused, double *out_341108216821724562) {
  H_13(state, unused, out_341108216821724562);
}
void pose_h_14(double *state, double *unused, double *out_6317482065898180081) {
  h_14(state, unused, out_6317482065898180081);
}
void pose_H_14(double *state, double *unused, double *out_409858814185427166) {
  H_14(state, unused, out_409858814185427166);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
