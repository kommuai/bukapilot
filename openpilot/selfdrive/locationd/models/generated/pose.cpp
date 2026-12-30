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
void err_fun(double *nom_x, double *delta_x, double *out_2307298772650984098) {
   out_2307298772650984098[0] = delta_x[0] + nom_x[0];
   out_2307298772650984098[1] = delta_x[1] + nom_x[1];
   out_2307298772650984098[2] = delta_x[2] + nom_x[2];
   out_2307298772650984098[3] = delta_x[3] + nom_x[3];
   out_2307298772650984098[4] = delta_x[4] + nom_x[4];
   out_2307298772650984098[5] = delta_x[5] + nom_x[5];
   out_2307298772650984098[6] = delta_x[6] + nom_x[6];
   out_2307298772650984098[7] = delta_x[7] + nom_x[7];
   out_2307298772650984098[8] = delta_x[8] + nom_x[8];
   out_2307298772650984098[9] = delta_x[9] + nom_x[9];
   out_2307298772650984098[10] = delta_x[10] + nom_x[10];
   out_2307298772650984098[11] = delta_x[11] + nom_x[11];
   out_2307298772650984098[12] = delta_x[12] + nom_x[12];
   out_2307298772650984098[13] = delta_x[13] + nom_x[13];
   out_2307298772650984098[14] = delta_x[14] + nom_x[14];
   out_2307298772650984098[15] = delta_x[15] + nom_x[15];
   out_2307298772650984098[16] = delta_x[16] + nom_x[16];
   out_2307298772650984098[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_5156356982918876495) {
   out_5156356982918876495[0] = -nom_x[0] + true_x[0];
   out_5156356982918876495[1] = -nom_x[1] + true_x[1];
   out_5156356982918876495[2] = -nom_x[2] + true_x[2];
   out_5156356982918876495[3] = -nom_x[3] + true_x[3];
   out_5156356982918876495[4] = -nom_x[4] + true_x[4];
   out_5156356982918876495[5] = -nom_x[5] + true_x[5];
   out_5156356982918876495[6] = -nom_x[6] + true_x[6];
   out_5156356982918876495[7] = -nom_x[7] + true_x[7];
   out_5156356982918876495[8] = -nom_x[8] + true_x[8];
   out_5156356982918876495[9] = -nom_x[9] + true_x[9];
   out_5156356982918876495[10] = -nom_x[10] + true_x[10];
   out_5156356982918876495[11] = -nom_x[11] + true_x[11];
   out_5156356982918876495[12] = -nom_x[12] + true_x[12];
   out_5156356982918876495[13] = -nom_x[13] + true_x[13];
   out_5156356982918876495[14] = -nom_x[14] + true_x[14];
   out_5156356982918876495[15] = -nom_x[15] + true_x[15];
   out_5156356982918876495[16] = -nom_x[16] + true_x[16];
   out_5156356982918876495[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_2859659359942202070) {
   out_2859659359942202070[0] = 1.0;
   out_2859659359942202070[1] = 0.0;
   out_2859659359942202070[2] = 0.0;
   out_2859659359942202070[3] = 0.0;
   out_2859659359942202070[4] = 0.0;
   out_2859659359942202070[5] = 0.0;
   out_2859659359942202070[6] = 0.0;
   out_2859659359942202070[7] = 0.0;
   out_2859659359942202070[8] = 0.0;
   out_2859659359942202070[9] = 0.0;
   out_2859659359942202070[10] = 0.0;
   out_2859659359942202070[11] = 0.0;
   out_2859659359942202070[12] = 0.0;
   out_2859659359942202070[13] = 0.0;
   out_2859659359942202070[14] = 0.0;
   out_2859659359942202070[15] = 0.0;
   out_2859659359942202070[16] = 0.0;
   out_2859659359942202070[17] = 0.0;
   out_2859659359942202070[18] = 0.0;
   out_2859659359942202070[19] = 1.0;
   out_2859659359942202070[20] = 0.0;
   out_2859659359942202070[21] = 0.0;
   out_2859659359942202070[22] = 0.0;
   out_2859659359942202070[23] = 0.0;
   out_2859659359942202070[24] = 0.0;
   out_2859659359942202070[25] = 0.0;
   out_2859659359942202070[26] = 0.0;
   out_2859659359942202070[27] = 0.0;
   out_2859659359942202070[28] = 0.0;
   out_2859659359942202070[29] = 0.0;
   out_2859659359942202070[30] = 0.0;
   out_2859659359942202070[31] = 0.0;
   out_2859659359942202070[32] = 0.0;
   out_2859659359942202070[33] = 0.0;
   out_2859659359942202070[34] = 0.0;
   out_2859659359942202070[35] = 0.0;
   out_2859659359942202070[36] = 0.0;
   out_2859659359942202070[37] = 0.0;
   out_2859659359942202070[38] = 1.0;
   out_2859659359942202070[39] = 0.0;
   out_2859659359942202070[40] = 0.0;
   out_2859659359942202070[41] = 0.0;
   out_2859659359942202070[42] = 0.0;
   out_2859659359942202070[43] = 0.0;
   out_2859659359942202070[44] = 0.0;
   out_2859659359942202070[45] = 0.0;
   out_2859659359942202070[46] = 0.0;
   out_2859659359942202070[47] = 0.0;
   out_2859659359942202070[48] = 0.0;
   out_2859659359942202070[49] = 0.0;
   out_2859659359942202070[50] = 0.0;
   out_2859659359942202070[51] = 0.0;
   out_2859659359942202070[52] = 0.0;
   out_2859659359942202070[53] = 0.0;
   out_2859659359942202070[54] = 0.0;
   out_2859659359942202070[55] = 0.0;
   out_2859659359942202070[56] = 0.0;
   out_2859659359942202070[57] = 1.0;
   out_2859659359942202070[58] = 0.0;
   out_2859659359942202070[59] = 0.0;
   out_2859659359942202070[60] = 0.0;
   out_2859659359942202070[61] = 0.0;
   out_2859659359942202070[62] = 0.0;
   out_2859659359942202070[63] = 0.0;
   out_2859659359942202070[64] = 0.0;
   out_2859659359942202070[65] = 0.0;
   out_2859659359942202070[66] = 0.0;
   out_2859659359942202070[67] = 0.0;
   out_2859659359942202070[68] = 0.0;
   out_2859659359942202070[69] = 0.0;
   out_2859659359942202070[70] = 0.0;
   out_2859659359942202070[71] = 0.0;
   out_2859659359942202070[72] = 0.0;
   out_2859659359942202070[73] = 0.0;
   out_2859659359942202070[74] = 0.0;
   out_2859659359942202070[75] = 0.0;
   out_2859659359942202070[76] = 1.0;
   out_2859659359942202070[77] = 0.0;
   out_2859659359942202070[78] = 0.0;
   out_2859659359942202070[79] = 0.0;
   out_2859659359942202070[80] = 0.0;
   out_2859659359942202070[81] = 0.0;
   out_2859659359942202070[82] = 0.0;
   out_2859659359942202070[83] = 0.0;
   out_2859659359942202070[84] = 0.0;
   out_2859659359942202070[85] = 0.0;
   out_2859659359942202070[86] = 0.0;
   out_2859659359942202070[87] = 0.0;
   out_2859659359942202070[88] = 0.0;
   out_2859659359942202070[89] = 0.0;
   out_2859659359942202070[90] = 0.0;
   out_2859659359942202070[91] = 0.0;
   out_2859659359942202070[92] = 0.0;
   out_2859659359942202070[93] = 0.0;
   out_2859659359942202070[94] = 0.0;
   out_2859659359942202070[95] = 1.0;
   out_2859659359942202070[96] = 0.0;
   out_2859659359942202070[97] = 0.0;
   out_2859659359942202070[98] = 0.0;
   out_2859659359942202070[99] = 0.0;
   out_2859659359942202070[100] = 0.0;
   out_2859659359942202070[101] = 0.0;
   out_2859659359942202070[102] = 0.0;
   out_2859659359942202070[103] = 0.0;
   out_2859659359942202070[104] = 0.0;
   out_2859659359942202070[105] = 0.0;
   out_2859659359942202070[106] = 0.0;
   out_2859659359942202070[107] = 0.0;
   out_2859659359942202070[108] = 0.0;
   out_2859659359942202070[109] = 0.0;
   out_2859659359942202070[110] = 0.0;
   out_2859659359942202070[111] = 0.0;
   out_2859659359942202070[112] = 0.0;
   out_2859659359942202070[113] = 0.0;
   out_2859659359942202070[114] = 1.0;
   out_2859659359942202070[115] = 0.0;
   out_2859659359942202070[116] = 0.0;
   out_2859659359942202070[117] = 0.0;
   out_2859659359942202070[118] = 0.0;
   out_2859659359942202070[119] = 0.0;
   out_2859659359942202070[120] = 0.0;
   out_2859659359942202070[121] = 0.0;
   out_2859659359942202070[122] = 0.0;
   out_2859659359942202070[123] = 0.0;
   out_2859659359942202070[124] = 0.0;
   out_2859659359942202070[125] = 0.0;
   out_2859659359942202070[126] = 0.0;
   out_2859659359942202070[127] = 0.0;
   out_2859659359942202070[128] = 0.0;
   out_2859659359942202070[129] = 0.0;
   out_2859659359942202070[130] = 0.0;
   out_2859659359942202070[131] = 0.0;
   out_2859659359942202070[132] = 0.0;
   out_2859659359942202070[133] = 1.0;
   out_2859659359942202070[134] = 0.0;
   out_2859659359942202070[135] = 0.0;
   out_2859659359942202070[136] = 0.0;
   out_2859659359942202070[137] = 0.0;
   out_2859659359942202070[138] = 0.0;
   out_2859659359942202070[139] = 0.0;
   out_2859659359942202070[140] = 0.0;
   out_2859659359942202070[141] = 0.0;
   out_2859659359942202070[142] = 0.0;
   out_2859659359942202070[143] = 0.0;
   out_2859659359942202070[144] = 0.0;
   out_2859659359942202070[145] = 0.0;
   out_2859659359942202070[146] = 0.0;
   out_2859659359942202070[147] = 0.0;
   out_2859659359942202070[148] = 0.0;
   out_2859659359942202070[149] = 0.0;
   out_2859659359942202070[150] = 0.0;
   out_2859659359942202070[151] = 0.0;
   out_2859659359942202070[152] = 1.0;
   out_2859659359942202070[153] = 0.0;
   out_2859659359942202070[154] = 0.0;
   out_2859659359942202070[155] = 0.0;
   out_2859659359942202070[156] = 0.0;
   out_2859659359942202070[157] = 0.0;
   out_2859659359942202070[158] = 0.0;
   out_2859659359942202070[159] = 0.0;
   out_2859659359942202070[160] = 0.0;
   out_2859659359942202070[161] = 0.0;
   out_2859659359942202070[162] = 0.0;
   out_2859659359942202070[163] = 0.0;
   out_2859659359942202070[164] = 0.0;
   out_2859659359942202070[165] = 0.0;
   out_2859659359942202070[166] = 0.0;
   out_2859659359942202070[167] = 0.0;
   out_2859659359942202070[168] = 0.0;
   out_2859659359942202070[169] = 0.0;
   out_2859659359942202070[170] = 0.0;
   out_2859659359942202070[171] = 1.0;
   out_2859659359942202070[172] = 0.0;
   out_2859659359942202070[173] = 0.0;
   out_2859659359942202070[174] = 0.0;
   out_2859659359942202070[175] = 0.0;
   out_2859659359942202070[176] = 0.0;
   out_2859659359942202070[177] = 0.0;
   out_2859659359942202070[178] = 0.0;
   out_2859659359942202070[179] = 0.0;
   out_2859659359942202070[180] = 0.0;
   out_2859659359942202070[181] = 0.0;
   out_2859659359942202070[182] = 0.0;
   out_2859659359942202070[183] = 0.0;
   out_2859659359942202070[184] = 0.0;
   out_2859659359942202070[185] = 0.0;
   out_2859659359942202070[186] = 0.0;
   out_2859659359942202070[187] = 0.0;
   out_2859659359942202070[188] = 0.0;
   out_2859659359942202070[189] = 0.0;
   out_2859659359942202070[190] = 1.0;
   out_2859659359942202070[191] = 0.0;
   out_2859659359942202070[192] = 0.0;
   out_2859659359942202070[193] = 0.0;
   out_2859659359942202070[194] = 0.0;
   out_2859659359942202070[195] = 0.0;
   out_2859659359942202070[196] = 0.0;
   out_2859659359942202070[197] = 0.0;
   out_2859659359942202070[198] = 0.0;
   out_2859659359942202070[199] = 0.0;
   out_2859659359942202070[200] = 0.0;
   out_2859659359942202070[201] = 0.0;
   out_2859659359942202070[202] = 0.0;
   out_2859659359942202070[203] = 0.0;
   out_2859659359942202070[204] = 0.0;
   out_2859659359942202070[205] = 0.0;
   out_2859659359942202070[206] = 0.0;
   out_2859659359942202070[207] = 0.0;
   out_2859659359942202070[208] = 0.0;
   out_2859659359942202070[209] = 1.0;
   out_2859659359942202070[210] = 0.0;
   out_2859659359942202070[211] = 0.0;
   out_2859659359942202070[212] = 0.0;
   out_2859659359942202070[213] = 0.0;
   out_2859659359942202070[214] = 0.0;
   out_2859659359942202070[215] = 0.0;
   out_2859659359942202070[216] = 0.0;
   out_2859659359942202070[217] = 0.0;
   out_2859659359942202070[218] = 0.0;
   out_2859659359942202070[219] = 0.0;
   out_2859659359942202070[220] = 0.0;
   out_2859659359942202070[221] = 0.0;
   out_2859659359942202070[222] = 0.0;
   out_2859659359942202070[223] = 0.0;
   out_2859659359942202070[224] = 0.0;
   out_2859659359942202070[225] = 0.0;
   out_2859659359942202070[226] = 0.0;
   out_2859659359942202070[227] = 0.0;
   out_2859659359942202070[228] = 1.0;
   out_2859659359942202070[229] = 0.0;
   out_2859659359942202070[230] = 0.0;
   out_2859659359942202070[231] = 0.0;
   out_2859659359942202070[232] = 0.0;
   out_2859659359942202070[233] = 0.0;
   out_2859659359942202070[234] = 0.0;
   out_2859659359942202070[235] = 0.0;
   out_2859659359942202070[236] = 0.0;
   out_2859659359942202070[237] = 0.0;
   out_2859659359942202070[238] = 0.0;
   out_2859659359942202070[239] = 0.0;
   out_2859659359942202070[240] = 0.0;
   out_2859659359942202070[241] = 0.0;
   out_2859659359942202070[242] = 0.0;
   out_2859659359942202070[243] = 0.0;
   out_2859659359942202070[244] = 0.0;
   out_2859659359942202070[245] = 0.0;
   out_2859659359942202070[246] = 0.0;
   out_2859659359942202070[247] = 1.0;
   out_2859659359942202070[248] = 0.0;
   out_2859659359942202070[249] = 0.0;
   out_2859659359942202070[250] = 0.0;
   out_2859659359942202070[251] = 0.0;
   out_2859659359942202070[252] = 0.0;
   out_2859659359942202070[253] = 0.0;
   out_2859659359942202070[254] = 0.0;
   out_2859659359942202070[255] = 0.0;
   out_2859659359942202070[256] = 0.0;
   out_2859659359942202070[257] = 0.0;
   out_2859659359942202070[258] = 0.0;
   out_2859659359942202070[259] = 0.0;
   out_2859659359942202070[260] = 0.0;
   out_2859659359942202070[261] = 0.0;
   out_2859659359942202070[262] = 0.0;
   out_2859659359942202070[263] = 0.0;
   out_2859659359942202070[264] = 0.0;
   out_2859659359942202070[265] = 0.0;
   out_2859659359942202070[266] = 1.0;
   out_2859659359942202070[267] = 0.0;
   out_2859659359942202070[268] = 0.0;
   out_2859659359942202070[269] = 0.0;
   out_2859659359942202070[270] = 0.0;
   out_2859659359942202070[271] = 0.0;
   out_2859659359942202070[272] = 0.0;
   out_2859659359942202070[273] = 0.0;
   out_2859659359942202070[274] = 0.0;
   out_2859659359942202070[275] = 0.0;
   out_2859659359942202070[276] = 0.0;
   out_2859659359942202070[277] = 0.0;
   out_2859659359942202070[278] = 0.0;
   out_2859659359942202070[279] = 0.0;
   out_2859659359942202070[280] = 0.0;
   out_2859659359942202070[281] = 0.0;
   out_2859659359942202070[282] = 0.0;
   out_2859659359942202070[283] = 0.0;
   out_2859659359942202070[284] = 0.0;
   out_2859659359942202070[285] = 1.0;
   out_2859659359942202070[286] = 0.0;
   out_2859659359942202070[287] = 0.0;
   out_2859659359942202070[288] = 0.0;
   out_2859659359942202070[289] = 0.0;
   out_2859659359942202070[290] = 0.0;
   out_2859659359942202070[291] = 0.0;
   out_2859659359942202070[292] = 0.0;
   out_2859659359942202070[293] = 0.0;
   out_2859659359942202070[294] = 0.0;
   out_2859659359942202070[295] = 0.0;
   out_2859659359942202070[296] = 0.0;
   out_2859659359942202070[297] = 0.0;
   out_2859659359942202070[298] = 0.0;
   out_2859659359942202070[299] = 0.0;
   out_2859659359942202070[300] = 0.0;
   out_2859659359942202070[301] = 0.0;
   out_2859659359942202070[302] = 0.0;
   out_2859659359942202070[303] = 0.0;
   out_2859659359942202070[304] = 1.0;
   out_2859659359942202070[305] = 0.0;
   out_2859659359942202070[306] = 0.0;
   out_2859659359942202070[307] = 0.0;
   out_2859659359942202070[308] = 0.0;
   out_2859659359942202070[309] = 0.0;
   out_2859659359942202070[310] = 0.0;
   out_2859659359942202070[311] = 0.0;
   out_2859659359942202070[312] = 0.0;
   out_2859659359942202070[313] = 0.0;
   out_2859659359942202070[314] = 0.0;
   out_2859659359942202070[315] = 0.0;
   out_2859659359942202070[316] = 0.0;
   out_2859659359942202070[317] = 0.0;
   out_2859659359942202070[318] = 0.0;
   out_2859659359942202070[319] = 0.0;
   out_2859659359942202070[320] = 0.0;
   out_2859659359942202070[321] = 0.0;
   out_2859659359942202070[322] = 0.0;
   out_2859659359942202070[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_7494063659846426283) {
   out_7494063659846426283[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_7494063659846426283[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_7494063659846426283[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_7494063659846426283[3] = dt*state[12] + state[3];
   out_7494063659846426283[4] = dt*state[13] + state[4];
   out_7494063659846426283[5] = dt*state[14] + state[5];
   out_7494063659846426283[6] = state[6];
   out_7494063659846426283[7] = state[7];
   out_7494063659846426283[8] = state[8];
   out_7494063659846426283[9] = state[9];
   out_7494063659846426283[10] = state[10];
   out_7494063659846426283[11] = state[11];
   out_7494063659846426283[12] = state[12];
   out_7494063659846426283[13] = state[13];
   out_7494063659846426283[14] = state[14];
   out_7494063659846426283[15] = state[15];
   out_7494063659846426283[16] = state[16];
   out_7494063659846426283[17] = state[17];
}
void F_fun(double *state, double dt, double *out_1014315398311785887) {
   out_1014315398311785887[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_1014315398311785887[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_1014315398311785887[2] = 0;
   out_1014315398311785887[3] = 0;
   out_1014315398311785887[4] = 0;
   out_1014315398311785887[5] = 0;
   out_1014315398311785887[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_1014315398311785887[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_1014315398311785887[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_1014315398311785887[9] = 0;
   out_1014315398311785887[10] = 0;
   out_1014315398311785887[11] = 0;
   out_1014315398311785887[12] = 0;
   out_1014315398311785887[13] = 0;
   out_1014315398311785887[14] = 0;
   out_1014315398311785887[15] = 0;
   out_1014315398311785887[16] = 0;
   out_1014315398311785887[17] = 0;
   out_1014315398311785887[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_1014315398311785887[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_1014315398311785887[20] = 0;
   out_1014315398311785887[21] = 0;
   out_1014315398311785887[22] = 0;
   out_1014315398311785887[23] = 0;
   out_1014315398311785887[24] = 0;
   out_1014315398311785887[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_1014315398311785887[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_1014315398311785887[27] = 0;
   out_1014315398311785887[28] = 0;
   out_1014315398311785887[29] = 0;
   out_1014315398311785887[30] = 0;
   out_1014315398311785887[31] = 0;
   out_1014315398311785887[32] = 0;
   out_1014315398311785887[33] = 0;
   out_1014315398311785887[34] = 0;
   out_1014315398311785887[35] = 0;
   out_1014315398311785887[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_1014315398311785887[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_1014315398311785887[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_1014315398311785887[39] = 0;
   out_1014315398311785887[40] = 0;
   out_1014315398311785887[41] = 0;
   out_1014315398311785887[42] = 0;
   out_1014315398311785887[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_1014315398311785887[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_1014315398311785887[45] = 0;
   out_1014315398311785887[46] = 0;
   out_1014315398311785887[47] = 0;
   out_1014315398311785887[48] = 0;
   out_1014315398311785887[49] = 0;
   out_1014315398311785887[50] = 0;
   out_1014315398311785887[51] = 0;
   out_1014315398311785887[52] = 0;
   out_1014315398311785887[53] = 0;
   out_1014315398311785887[54] = 0;
   out_1014315398311785887[55] = 0;
   out_1014315398311785887[56] = 0;
   out_1014315398311785887[57] = 1;
   out_1014315398311785887[58] = 0;
   out_1014315398311785887[59] = 0;
   out_1014315398311785887[60] = 0;
   out_1014315398311785887[61] = 0;
   out_1014315398311785887[62] = 0;
   out_1014315398311785887[63] = 0;
   out_1014315398311785887[64] = 0;
   out_1014315398311785887[65] = 0;
   out_1014315398311785887[66] = dt;
   out_1014315398311785887[67] = 0;
   out_1014315398311785887[68] = 0;
   out_1014315398311785887[69] = 0;
   out_1014315398311785887[70] = 0;
   out_1014315398311785887[71] = 0;
   out_1014315398311785887[72] = 0;
   out_1014315398311785887[73] = 0;
   out_1014315398311785887[74] = 0;
   out_1014315398311785887[75] = 0;
   out_1014315398311785887[76] = 1;
   out_1014315398311785887[77] = 0;
   out_1014315398311785887[78] = 0;
   out_1014315398311785887[79] = 0;
   out_1014315398311785887[80] = 0;
   out_1014315398311785887[81] = 0;
   out_1014315398311785887[82] = 0;
   out_1014315398311785887[83] = 0;
   out_1014315398311785887[84] = 0;
   out_1014315398311785887[85] = dt;
   out_1014315398311785887[86] = 0;
   out_1014315398311785887[87] = 0;
   out_1014315398311785887[88] = 0;
   out_1014315398311785887[89] = 0;
   out_1014315398311785887[90] = 0;
   out_1014315398311785887[91] = 0;
   out_1014315398311785887[92] = 0;
   out_1014315398311785887[93] = 0;
   out_1014315398311785887[94] = 0;
   out_1014315398311785887[95] = 1;
   out_1014315398311785887[96] = 0;
   out_1014315398311785887[97] = 0;
   out_1014315398311785887[98] = 0;
   out_1014315398311785887[99] = 0;
   out_1014315398311785887[100] = 0;
   out_1014315398311785887[101] = 0;
   out_1014315398311785887[102] = 0;
   out_1014315398311785887[103] = 0;
   out_1014315398311785887[104] = dt;
   out_1014315398311785887[105] = 0;
   out_1014315398311785887[106] = 0;
   out_1014315398311785887[107] = 0;
   out_1014315398311785887[108] = 0;
   out_1014315398311785887[109] = 0;
   out_1014315398311785887[110] = 0;
   out_1014315398311785887[111] = 0;
   out_1014315398311785887[112] = 0;
   out_1014315398311785887[113] = 0;
   out_1014315398311785887[114] = 1;
   out_1014315398311785887[115] = 0;
   out_1014315398311785887[116] = 0;
   out_1014315398311785887[117] = 0;
   out_1014315398311785887[118] = 0;
   out_1014315398311785887[119] = 0;
   out_1014315398311785887[120] = 0;
   out_1014315398311785887[121] = 0;
   out_1014315398311785887[122] = 0;
   out_1014315398311785887[123] = 0;
   out_1014315398311785887[124] = 0;
   out_1014315398311785887[125] = 0;
   out_1014315398311785887[126] = 0;
   out_1014315398311785887[127] = 0;
   out_1014315398311785887[128] = 0;
   out_1014315398311785887[129] = 0;
   out_1014315398311785887[130] = 0;
   out_1014315398311785887[131] = 0;
   out_1014315398311785887[132] = 0;
   out_1014315398311785887[133] = 1;
   out_1014315398311785887[134] = 0;
   out_1014315398311785887[135] = 0;
   out_1014315398311785887[136] = 0;
   out_1014315398311785887[137] = 0;
   out_1014315398311785887[138] = 0;
   out_1014315398311785887[139] = 0;
   out_1014315398311785887[140] = 0;
   out_1014315398311785887[141] = 0;
   out_1014315398311785887[142] = 0;
   out_1014315398311785887[143] = 0;
   out_1014315398311785887[144] = 0;
   out_1014315398311785887[145] = 0;
   out_1014315398311785887[146] = 0;
   out_1014315398311785887[147] = 0;
   out_1014315398311785887[148] = 0;
   out_1014315398311785887[149] = 0;
   out_1014315398311785887[150] = 0;
   out_1014315398311785887[151] = 0;
   out_1014315398311785887[152] = 1;
   out_1014315398311785887[153] = 0;
   out_1014315398311785887[154] = 0;
   out_1014315398311785887[155] = 0;
   out_1014315398311785887[156] = 0;
   out_1014315398311785887[157] = 0;
   out_1014315398311785887[158] = 0;
   out_1014315398311785887[159] = 0;
   out_1014315398311785887[160] = 0;
   out_1014315398311785887[161] = 0;
   out_1014315398311785887[162] = 0;
   out_1014315398311785887[163] = 0;
   out_1014315398311785887[164] = 0;
   out_1014315398311785887[165] = 0;
   out_1014315398311785887[166] = 0;
   out_1014315398311785887[167] = 0;
   out_1014315398311785887[168] = 0;
   out_1014315398311785887[169] = 0;
   out_1014315398311785887[170] = 0;
   out_1014315398311785887[171] = 1;
   out_1014315398311785887[172] = 0;
   out_1014315398311785887[173] = 0;
   out_1014315398311785887[174] = 0;
   out_1014315398311785887[175] = 0;
   out_1014315398311785887[176] = 0;
   out_1014315398311785887[177] = 0;
   out_1014315398311785887[178] = 0;
   out_1014315398311785887[179] = 0;
   out_1014315398311785887[180] = 0;
   out_1014315398311785887[181] = 0;
   out_1014315398311785887[182] = 0;
   out_1014315398311785887[183] = 0;
   out_1014315398311785887[184] = 0;
   out_1014315398311785887[185] = 0;
   out_1014315398311785887[186] = 0;
   out_1014315398311785887[187] = 0;
   out_1014315398311785887[188] = 0;
   out_1014315398311785887[189] = 0;
   out_1014315398311785887[190] = 1;
   out_1014315398311785887[191] = 0;
   out_1014315398311785887[192] = 0;
   out_1014315398311785887[193] = 0;
   out_1014315398311785887[194] = 0;
   out_1014315398311785887[195] = 0;
   out_1014315398311785887[196] = 0;
   out_1014315398311785887[197] = 0;
   out_1014315398311785887[198] = 0;
   out_1014315398311785887[199] = 0;
   out_1014315398311785887[200] = 0;
   out_1014315398311785887[201] = 0;
   out_1014315398311785887[202] = 0;
   out_1014315398311785887[203] = 0;
   out_1014315398311785887[204] = 0;
   out_1014315398311785887[205] = 0;
   out_1014315398311785887[206] = 0;
   out_1014315398311785887[207] = 0;
   out_1014315398311785887[208] = 0;
   out_1014315398311785887[209] = 1;
   out_1014315398311785887[210] = 0;
   out_1014315398311785887[211] = 0;
   out_1014315398311785887[212] = 0;
   out_1014315398311785887[213] = 0;
   out_1014315398311785887[214] = 0;
   out_1014315398311785887[215] = 0;
   out_1014315398311785887[216] = 0;
   out_1014315398311785887[217] = 0;
   out_1014315398311785887[218] = 0;
   out_1014315398311785887[219] = 0;
   out_1014315398311785887[220] = 0;
   out_1014315398311785887[221] = 0;
   out_1014315398311785887[222] = 0;
   out_1014315398311785887[223] = 0;
   out_1014315398311785887[224] = 0;
   out_1014315398311785887[225] = 0;
   out_1014315398311785887[226] = 0;
   out_1014315398311785887[227] = 0;
   out_1014315398311785887[228] = 1;
   out_1014315398311785887[229] = 0;
   out_1014315398311785887[230] = 0;
   out_1014315398311785887[231] = 0;
   out_1014315398311785887[232] = 0;
   out_1014315398311785887[233] = 0;
   out_1014315398311785887[234] = 0;
   out_1014315398311785887[235] = 0;
   out_1014315398311785887[236] = 0;
   out_1014315398311785887[237] = 0;
   out_1014315398311785887[238] = 0;
   out_1014315398311785887[239] = 0;
   out_1014315398311785887[240] = 0;
   out_1014315398311785887[241] = 0;
   out_1014315398311785887[242] = 0;
   out_1014315398311785887[243] = 0;
   out_1014315398311785887[244] = 0;
   out_1014315398311785887[245] = 0;
   out_1014315398311785887[246] = 0;
   out_1014315398311785887[247] = 1;
   out_1014315398311785887[248] = 0;
   out_1014315398311785887[249] = 0;
   out_1014315398311785887[250] = 0;
   out_1014315398311785887[251] = 0;
   out_1014315398311785887[252] = 0;
   out_1014315398311785887[253] = 0;
   out_1014315398311785887[254] = 0;
   out_1014315398311785887[255] = 0;
   out_1014315398311785887[256] = 0;
   out_1014315398311785887[257] = 0;
   out_1014315398311785887[258] = 0;
   out_1014315398311785887[259] = 0;
   out_1014315398311785887[260] = 0;
   out_1014315398311785887[261] = 0;
   out_1014315398311785887[262] = 0;
   out_1014315398311785887[263] = 0;
   out_1014315398311785887[264] = 0;
   out_1014315398311785887[265] = 0;
   out_1014315398311785887[266] = 1;
   out_1014315398311785887[267] = 0;
   out_1014315398311785887[268] = 0;
   out_1014315398311785887[269] = 0;
   out_1014315398311785887[270] = 0;
   out_1014315398311785887[271] = 0;
   out_1014315398311785887[272] = 0;
   out_1014315398311785887[273] = 0;
   out_1014315398311785887[274] = 0;
   out_1014315398311785887[275] = 0;
   out_1014315398311785887[276] = 0;
   out_1014315398311785887[277] = 0;
   out_1014315398311785887[278] = 0;
   out_1014315398311785887[279] = 0;
   out_1014315398311785887[280] = 0;
   out_1014315398311785887[281] = 0;
   out_1014315398311785887[282] = 0;
   out_1014315398311785887[283] = 0;
   out_1014315398311785887[284] = 0;
   out_1014315398311785887[285] = 1;
   out_1014315398311785887[286] = 0;
   out_1014315398311785887[287] = 0;
   out_1014315398311785887[288] = 0;
   out_1014315398311785887[289] = 0;
   out_1014315398311785887[290] = 0;
   out_1014315398311785887[291] = 0;
   out_1014315398311785887[292] = 0;
   out_1014315398311785887[293] = 0;
   out_1014315398311785887[294] = 0;
   out_1014315398311785887[295] = 0;
   out_1014315398311785887[296] = 0;
   out_1014315398311785887[297] = 0;
   out_1014315398311785887[298] = 0;
   out_1014315398311785887[299] = 0;
   out_1014315398311785887[300] = 0;
   out_1014315398311785887[301] = 0;
   out_1014315398311785887[302] = 0;
   out_1014315398311785887[303] = 0;
   out_1014315398311785887[304] = 1;
   out_1014315398311785887[305] = 0;
   out_1014315398311785887[306] = 0;
   out_1014315398311785887[307] = 0;
   out_1014315398311785887[308] = 0;
   out_1014315398311785887[309] = 0;
   out_1014315398311785887[310] = 0;
   out_1014315398311785887[311] = 0;
   out_1014315398311785887[312] = 0;
   out_1014315398311785887[313] = 0;
   out_1014315398311785887[314] = 0;
   out_1014315398311785887[315] = 0;
   out_1014315398311785887[316] = 0;
   out_1014315398311785887[317] = 0;
   out_1014315398311785887[318] = 0;
   out_1014315398311785887[319] = 0;
   out_1014315398311785887[320] = 0;
   out_1014315398311785887[321] = 0;
   out_1014315398311785887[322] = 0;
   out_1014315398311785887[323] = 1;
}
void h_4(double *state, double *unused, double *out_2141398123227733795) {
   out_2141398123227733795[0] = state[6] + state[9];
   out_2141398123227733795[1] = state[7] + state[10];
   out_2141398123227733795[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_6642723047709528204) {
   out_6642723047709528204[0] = 0;
   out_6642723047709528204[1] = 0;
   out_6642723047709528204[2] = 0;
   out_6642723047709528204[3] = 0;
   out_6642723047709528204[4] = 0;
   out_6642723047709528204[5] = 0;
   out_6642723047709528204[6] = 1;
   out_6642723047709528204[7] = 0;
   out_6642723047709528204[8] = 0;
   out_6642723047709528204[9] = 1;
   out_6642723047709528204[10] = 0;
   out_6642723047709528204[11] = 0;
   out_6642723047709528204[12] = 0;
   out_6642723047709528204[13] = 0;
   out_6642723047709528204[14] = 0;
   out_6642723047709528204[15] = 0;
   out_6642723047709528204[16] = 0;
   out_6642723047709528204[17] = 0;
   out_6642723047709528204[18] = 0;
   out_6642723047709528204[19] = 0;
   out_6642723047709528204[20] = 0;
   out_6642723047709528204[21] = 0;
   out_6642723047709528204[22] = 0;
   out_6642723047709528204[23] = 0;
   out_6642723047709528204[24] = 0;
   out_6642723047709528204[25] = 1;
   out_6642723047709528204[26] = 0;
   out_6642723047709528204[27] = 0;
   out_6642723047709528204[28] = 1;
   out_6642723047709528204[29] = 0;
   out_6642723047709528204[30] = 0;
   out_6642723047709528204[31] = 0;
   out_6642723047709528204[32] = 0;
   out_6642723047709528204[33] = 0;
   out_6642723047709528204[34] = 0;
   out_6642723047709528204[35] = 0;
   out_6642723047709528204[36] = 0;
   out_6642723047709528204[37] = 0;
   out_6642723047709528204[38] = 0;
   out_6642723047709528204[39] = 0;
   out_6642723047709528204[40] = 0;
   out_6642723047709528204[41] = 0;
   out_6642723047709528204[42] = 0;
   out_6642723047709528204[43] = 0;
   out_6642723047709528204[44] = 1;
   out_6642723047709528204[45] = 0;
   out_6642723047709528204[46] = 0;
   out_6642723047709528204[47] = 1;
   out_6642723047709528204[48] = 0;
   out_6642723047709528204[49] = 0;
   out_6642723047709528204[50] = 0;
   out_6642723047709528204[51] = 0;
   out_6642723047709528204[52] = 0;
   out_6642723047709528204[53] = 0;
}
void h_10(double *state, double *unused, double *out_4273477468477953123) {
   out_4273477468477953123[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_4273477468477953123[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_4273477468477953123[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_4148037404912506643) {
   out_4148037404912506643[0] = 0;
   out_4148037404912506643[1] = 9.8100000000000005*cos(state[1]);
   out_4148037404912506643[2] = 0;
   out_4148037404912506643[3] = 0;
   out_4148037404912506643[4] = -state[8];
   out_4148037404912506643[5] = state[7];
   out_4148037404912506643[6] = 0;
   out_4148037404912506643[7] = state[5];
   out_4148037404912506643[8] = -state[4];
   out_4148037404912506643[9] = 0;
   out_4148037404912506643[10] = 0;
   out_4148037404912506643[11] = 0;
   out_4148037404912506643[12] = 1;
   out_4148037404912506643[13] = 0;
   out_4148037404912506643[14] = 0;
   out_4148037404912506643[15] = 1;
   out_4148037404912506643[16] = 0;
   out_4148037404912506643[17] = 0;
   out_4148037404912506643[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_4148037404912506643[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_4148037404912506643[20] = 0;
   out_4148037404912506643[21] = state[8];
   out_4148037404912506643[22] = 0;
   out_4148037404912506643[23] = -state[6];
   out_4148037404912506643[24] = -state[5];
   out_4148037404912506643[25] = 0;
   out_4148037404912506643[26] = state[3];
   out_4148037404912506643[27] = 0;
   out_4148037404912506643[28] = 0;
   out_4148037404912506643[29] = 0;
   out_4148037404912506643[30] = 0;
   out_4148037404912506643[31] = 1;
   out_4148037404912506643[32] = 0;
   out_4148037404912506643[33] = 0;
   out_4148037404912506643[34] = 1;
   out_4148037404912506643[35] = 0;
   out_4148037404912506643[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_4148037404912506643[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_4148037404912506643[38] = 0;
   out_4148037404912506643[39] = -state[7];
   out_4148037404912506643[40] = state[6];
   out_4148037404912506643[41] = 0;
   out_4148037404912506643[42] = state[4];
   out_4148037404912506643[43] = -state[3];
   out_4148037404912506643[44] = 0;
   out_4148037404912506643[45] = 0;
   out_4148037404912506643[46] = 0;
   out_4148037404912506643[47] = 0;
   out_4148037404912506643[48] = 0;
   out_4148037404912506643[49] = 0;
   out_4148037404912506643[50] = 1;
   out_4148037404912506643[51] = 0;
   out_4148037404912506643[52] = 0;
   out_4148037404912506643[53] = 1;
}
void h_13(double *state, double *unused, double *out_4245967516758103093) {
   out_4245967516758103093[0] = state[3];
   out_4245967516758103093[1] = state[4];
   out_4245967516758103093[2] = state[5];
}
void H_13(double *state, double *unused, double *out_8591747200667690611) {
   out_8591747200667690611[0] = 0;
   out_8591747200667690611[1] = 0;
   out_8591747200667690611[2] = 0;
   out_8591747200667690611[3] = 1;
   out_8591747200667690611[4] = 0;
   out_8591747200667690611[5] = 0;
   out_8591747200667690611[6] = 0;
   out_8591747200667690611[7] = 0;
   out_8591747200667690611[8] = 0;
   out_8591747200667690611[9] = 0;
   out_8591747200667690611[10] = 0;
   out_8591747200667690611[11] = 0;
   out_8591747200667690611[12] = 0;
   out_8591747200667690611[13] = 0;
   out_8591747200667690611[14] = 0;
   out_8591747200667690611[15] = 0;
   out_8591747200667690611[16] = 0;
   out_8591747200667690611[17] = 0;
   out_8591747200667690611[18] = 0;
   out_8591747200667690611[19] = 0;
   out_8591747200667690611[20] = 0;
   out_8591747200667690611[21] = 0;
   out_8591747200667690611[22] = 1;
   out_8591747200667690611[23] = 0;
   out_8591747200667690611[24] = 0;
   out_8591747200667690611[25] = 0;
   out_8591747200667690611[26] = 0;
   out_8591747200667690611[27] = 0;
   out_8591747200667690611[28] = 0;
   out_8591747200667690611[29] = 0;
   out_8591747200667690611[30] = 0;
   out_8591747200667690611[31] = 0;
   out_8591747200667690611[32] = 0;
   out_8591747200667690611[33] = 0;
   out_8591747200667690611[34] = 0;
   out_8591747200667690611[35] = 0;
   out_8591747200667690611[36] = 0;
   out_8591747200667690611[37] = 0;
   out_8591747200667690611[38] = 0;
   out_8591747200667690611[39] = 0;
   out_8591747200667690611[40] = 0;
   out_8591747200667690611[41] = 1;
   out_8591747200667690611[42] = 0;
   out_8591747200667690611[43] = 0;
   out_8591747200667690611[44] = 0;
   out_8591747200667690611[45] = 0;
   out_8591747200667690611[46] = 0;
   out_8591747200667690611[47] = 0;
   out_8591747200667690611[48] = 0;
   out_8591747200667690611[49] = 0;
   out_8591747200667690611[50] = 0;
   out_8591747200667690611[51] = 0;
   out_8591747200667690611[52] = 0;
   out_8591747200667690611[53] = 0;
}
void h_14(double *state, double *unused, double *out_6095961114938865472) {
   out_6095961114938865472[0] = state[6];
   out_6095961114938865472[1] = state[7];
   out_6095961114938865472[2] = state[8];
}
void H_14(double *state, double *unused, double *out_7840780169660538883) {
   out_7840780169660538883[0] = 0;
   out_7840780169660538883[1] = 0;
   out_7840780169660538883[2] = 0;
   out_7840780169660538883[3] = 0;
   out_7840780169660538883[4] = 0;
   out_7840780169660538883[5] = 0;
   out_7840780169660538883[6] = 1;
   out_7840780169660538883[7] = 0;
   out_7840780169660538883[8] = 0;
   out_7840780169660538883[9] = 0;
   out_7840780169660538883[10] = 0;
   out_7840780169660538883[11] = 0;
   out_7840780169660538883[12] = 0;
   out_7840780169660538883[13] = 0;
   out_7840780169660538883[14] = 0;
   out_7840780169660538883[15] = 0;
   out_7840780169660538883[16] = 0;
   out_7840780169660538883[17] = 0;
   out_7840780169660538883[18] = 0;
   out_7840780169660538883[19] = 0;
   out_7840780169660538883[20] = 0;
   out_7840780169660538883[21] = 0;
   out_7840780169660538883[22] = 0;
   out_7840780169660538883[23] = 0;
   out_7840780169660538883[24] = 0;
   out_7840780169660538883[25] = 1;
   out_7840780169660538883[26] = 0;
   out_7840780169660538883[27] = 0;
   out_7840780169660538883[28] = 0;
   out_7840780169660538883[29] = 0;
   out_7840780169660538883[30] = 0;
   out_7840780169660538883[31] = 0;
   out_7840780169660538883[32] = 0;
   out_7840780169660538883[33] = 0;
   out_7840780169660538883[34] = 0;
   out_7840780169660538883[35] = 0;
   out_7840780169660538883[36] = 0;
   out_7840780169660538883[37] = 0;
   out_7840780169660538883[38] = 0;
   out_7840780169660538883[39] = 0;
   out_7840780169660538883[40] = 0;
   out_7840780169660538883[41] = 0;
   out_7840780169660538883[42] = 0;
   out_7840780169660538883[43] = 0;
   out_7840780169660538883[44] = 1;
   out_7840780169660538883[45] = 0;
   out_7840780169660538883[46] = 0;
   out_7840780169660538883[47] = 0;
   out_7840780169660538883[48] = 0;
   out_7840780169660538883[49] = 0;
   out_7840780169660538883[50] = 0;
   out_7840780169660538883[51] = 0;
   out_7840780169660538883[52] = 0;
   out_7840780169660538883[53] = 0;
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
void pose_err_fun(double *nom_x, double *delta_x, double *out_2307298772650984098) {
  err_fun(nom_x, delta_x, out_2307298772650984098);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_5156356982918876495) {
  inv_err_fun(nom_x, true_x, out_5156356982918876495);
}
void pose_H_mod_fun(double *state, double *out_2859659359942202070) {
  H_mod_fun(state, out_2859659359942202070);
}
void pose_f_fun(double *state, double dt, double *out_7494063659846426283) {
  f_fun(state,  dt, out_7494063659846426283);
}
void pose_F_fun(double *state, double dt, double *out_1014315398311785887) {
  F_fun(state,  dt, out_1014315398311785887);
}
void pose_h_4(double *state, double *unused, double *out_2141398123227733795) {
  h_4(state, unused, out_2141398123227733795);
}
void pose_H_4(double *state, double *unused, double *out_6642723047709528204) {
  H_4(state, unused, out_6642723047709528204);
}
void pose_h_10(double *state, double *unused, double *out_4273477468477953123) {
  h_10(state, unused, out_4273477468477953123);
}
void pose_H_10(double *state, double *unused, double *out_4148037404912506643) {
  H_10(state, unused, out_4148037404912506643);
}
void pose_h_13(double *state, double *unused, double *out_4245967516758103093) {
  h_13(state, unused, out_4245967516758103093);
}
void pose_H_13(double *state, double *unused, double *out_8591747200667690611) {
  H_13(state, unused, out_8591747200667690611);
}
void pose_h_14(double *state, double *unused, double *out_6095961114938865472) {
  h_14(state, unused, out_6095961114938865472);
}
void pose_H_14(double *state, double *unused, double *out_7840780169660538883) {
  H_14(state, unused, out_7840780169660538883);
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
