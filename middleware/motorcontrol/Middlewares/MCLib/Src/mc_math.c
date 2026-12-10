/**
  ******************************************************************************
  * @file    mc_math.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides mathematics functions useful for and specific to
  *          Motor Control.
  *
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "mc_math.h"
#include "mc_type.h"

/** @addtogroup MCSDK
  * @{
  */

/** @defgroup MC_Math Motor Control Math functions
  * @brief Motor Control Mathematic functions of the Motor Control SDK
  *
  * @todo Document the Motor Control Math "module".
  *
  * @{
  */

#define SQRT_3_OVER_2        (0.86602540378f)
#define DCOMSHIFT          FIXP30(1.0f - SQRT_3_OVER_2)

const fixp30_t OVM_Table[] = {
    1073855327, 1074195741, 1074536012, 1074876138, 1075102714, 1075442577, 1075668937, 1075895201, 1076121370, 1076234156,
    1076460158, 1076572824, 1076798660, 1076911207, 1077023708, 1077136161, 1077248566, 1077247827, 1077360162, 1077359400,
    1077471664, 1077470879, 1077583072, 1077582264, 1077581456, 1077580649, 1077579841, 1077579035, 1077578228, 1077577422,
    1077576616, 1077575811, 1077575006, 1077574201, 1077573396, 1077572592, 1077571789, 1077570985, 1077457583, 1077456804,
    1077456025, 1077455247, 1077454469, 1077453691, 1077452913, 1077452136, 1077451359, 1077450583, 1077449806, 1077449031,
    1077448255, 1077447480, 1077446705, 1077445930, 1077445156, 1077556581, 1077555784, 1077554987, 1077666319, 1077665499,
    1077664680, 1077775920, 1077775078, 1077886248, 1077997371, 1077996484, 1078107538, 1078218546, 1078217613, 1078328552,
    1078439444, 1078550291, 1078661091, 1078771845, 1078882553, 1078993215, 1079103831, 1079326086, 1079436586, 1079547041,
    1079657449, 1079879405, 1079989698, 1080211492, 1080321671, 1080543304, 1080653368, 1080874840, 1081096220, 1081206101,
    1081427320, 1081648448, 1081869484, 1082090428, 1082311281, 1082532042, 1082752712, 1082973290, 1083193777, 1083414172,
    1083634476, 1083854689, 1084074811, 1084405927, 1084625843, 1084845669, 1085176420, 1085396041, 1085615571, 1085945957,
    1086165283, 1086495419, 1086714541, 1087044428, 1087263346, 1087592983, 1087811697, 1088141085, 1088470337, 1088688735,
    1089017739, 1089346606, 1089564689, 1089893308, 1090221792, 1090550141, 1090767796, 1091095897, 1091423863, 1091751694,
    1092079390, 1092406951, 1092734378, 1092951271, 1093278451, 1093605496, 1093932407, 1094259184, 1094585826, 1094912334,
    1095238709, 1095564949, 1095891055, 1096217027, 1096542866, 1096868571, 1097194142, 1097519580, 1097954944, 1098280093,
    1098605108, 1098929990, 1099254739, 1099579355, 1099903838, 1100338090, 1100662285, 1100986347, 1101310277, 1101743886,
    1102067529, 1102391038, 1102824161, 1103147384, 1103470475, 1103903111, 1104225916, 1104658221, 1104980740, 1105412715,
    1105734948, 1106166592, 1106598061, 1106919855, 1107350994, 1107781957, 1108103313, 1108533948, 1108964406, 1109394690,
    1109824798, 1110254731, 1110684489, 1111114071, 1111543480, 1111972713, 1112401772, 1112939843, 1113368530, 1113906186,
    1114334503, 1114871743, 1115299690, 1115836517, 1116373125, 1116800506, 1117336701, 1117872678, 1118408438, 1119052901,
    1119588204, 1120123290, 1120767013, 1121301643, 1121944867, 1122587830, 1123121766, 1123764230, 1124406434, 1125157078,
    1125798740, 1126440143, 1127189920, 1127939393, 1128579973, 1129328863, 1130077449, 1130825733, 1131682217, 1132429875,
    1133285689, 1134141157, 1134996280, 1135851057, 1136705490, 1137559577, 1138521648, 1139483330, 1140444624, 1141405530,
    1142366049, 1143434400, 1144502319, 1145461634, 1146636867, 1147703496, 1148769696, 1149943554, 1151116939, 1152289852,
    1153570316, 1154742263, 1156021718, 1157300659, 1158579085, 1159964911, 1161350180, 1162734893, 1164119049, 1165610476,
    1166993498, 1168591533, 1170081165, 1171677939, 1173166353, 1174869564, 1176464417, 1178166285, 1179867469, 1181567972,
    1183375383, 1185182069, 1186988032, 1188900796, 1190812794, 1192724026, 1194741953, 1196759073, 1198775386, 1200790892,
    1202912965, 1205034191, 1207261899, 1209488717, 1211714644, 1214046949, 1216378323, 1218708765, 1221145479, 1223581220,
    1226123149, 1228664063, 1231203963, 1233849946, 1236494873, 1239138745, 1241888595, 1244637349, 1247491996, 1250345505,
    1253197878, 1256156039, 1259113023, 1262175712, 1265237181, 1268404272, 1271570103, 1274734674, 1278004762, 1281273551,
    1284647773, 1288020654, 1291392194, 1294869064, 1298451203, 1302031918, 1305611211, 1309295669, 1312978664, 1316660197,
    1320446791, 1324338383, 1328228432, 1332116939, 1336110341, 1340208576, 1344198792, 1348400174, 1352493540, 1356691615,
    1360994340, 1365295360, 1369700947, 1374104790, 1378506891, 1383013455, 1387518237, 1392127401, 1396734743, 1401446385,
    1406156165, 1410864084, 1415676202, 1420592457, 1425506770, 1430419143, 1435435551, 1440449980, 1445462430, 1450578815,
    1455799073, 1461017272, 1466233413, 1471553328, 1476871145, 1482186867, 1487606260, 1493129265, 1498544369, 1504063045,
    1509685232, 1515305205, 1520922967, 1526538519, 1532257461, 1537974154, 1543794158, 1549611874, 1555427302, 1561345942,
    1567262256, 1573176245, 1579087912, 1585102671, 1591115068, 1597230478, 1603238136, 1609348767, 1615457001, 1621668128,
    1627771551, 1633977830, 1640181675, 1646383089, 1652687259, 1660671610, 1669704286, 1678733423, 1687969234, 1697306512,
    1706640136, 1716180192, 1725821537, 1735564112, 1745407857, 1755352714, 1765398622, 1775545524, 1785688459, 1796037189,
    1806591590, 1817141870, 1827792847, 1838544462, 1849396656, 1860349371, 1871402547, 1882660840, 1893914742, 1905268930,
    1916827997, 1928382559, 1940037230, 1951896544, 1963751238, 1975810418, 1987864901, 2000123713, 2012377753, 2024835963
};

/* Private macro -------------------------------------------------------------*/

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__( ( section ( ".ccmram" ) ) )
#endif
#endif

/* Three phase input Clarke transformation
 *
 * Ialpha = 2/3(Ia) - 1/3(Ib+Ic)
 * Ibeta  = 1/sqrt(3) (Ib-Ic)
 *        = (Ib - Ic) * 1/sqrt(3)
 *
 * All inputs must be normalized to a maximum value of (+/-) 1.0 in fixp30_t
 */
Currents_Iab_t MCM_Clarke_Current( const Currents_Irst_t Irst )
{
  Currents_Iab_t Iab;

  Iab.A = FIXP30_mpy(Irst.R, FIXP30(2.0f / 3.0f)) - FIXP30_mpy(Irst.S + Irst.T, FIXP30(1.0f / 3.0f));
  Iab.B = FIXP30_mpy((Irst.S - Irst.T), FIXP30(0.577350269));

  return (Iab);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
/* Three phase input Clarke transformation
 *
 * Ialpha = 2/3(Ia) - 1/3(Ib+Ic)
 * Ibeta  = 1/sqrt(3) (Ib-Ic)
 *        = (Ib - Ic) * 1/sqrt(3)
 *
 * All inputs must be normalized to a between 0.0 and 1.0 (inclusive) in fixp30_t
 */
Voltages_Uab_t MCM_Clarke_Voltage( const Voltages_Urst_t Urst )
{
  Voltages_Uab_t Uab;

  Uab.A   = FIXP30_mpy(Urst.R, FIXP30(2.0f / 3.0f)) - FIXP30_mpy(Urst.S + Urst.T, FIXP30(1.0f / 3.0f));
  Uab.B   = FIXP30_mpy((Urst.S - Urst.T), FIXP30(0.577350269));

  return (Uab);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
Currents_Idq_t MCM_Park_Current( Currents_Iab_t Iab, FIXP_CosSin_t* cosSin )
{
  Currents_Idq_t Idq;

//  Idq.D = Iab.A * cos(theta) + Iab.B * sin(theta);
  Idq.D = FIXP30_mpy(Iab.A, cosSin->cos) + FIXP30_mpy(Iab.B, cosSin->sin);

//  Idq.Q = Iab.B * cos(theta) - Iab.A * sin(theta);
  Idq.Q = FIXP30_mpy(Iab.B, cosSin->cos) - FIXP30_mpy(Iab.A, cosSin->sin);

  return (Idq);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
Voltages_Udq_t MCM_Park_Voltage( Voltages_Uab_t Uab, FIXP_CosSin_t* cosSin )
{
  // The Current and Voltage variants of the Park function are the same, except for the data types
  Voltages_Udq_t Udq;

//  Idq.D = Iab.A * cos(theta) + Iab.B * sin(theta);
  Udq.D = FIXP30_mpy(Uab.A, cosSin->cos) + FIXP30_mpy(Uab.B, cosSin->sin);

//  Idq.Q = Iab.B * cos(theta) - Iab.A * sin(theta);
  Udq.Q = FIXP30_mpy(Uab.B, cosSin->cos) - FIXP30_mpy(Uab.A, cosSin->sin);

  return (Udq);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
Duty_Dab_t MCM_Inv_Park_Duty( Duty_Ddq_t Ddq, FIXP_CosSin_t* cosSin )
{
  Duty_Dab_t Dab;

  Dab.A = FIXP30_mpy(Ddq.D, cosSin->cos) - FIXP30_mpy(Ddq.Q, cosSin->sin);
  Dab.B = FIXP30_mpy(Ddq.Q, cosSin->cos) + FIXP30_mpy(Ddq.D, cosSin->sin);

  return (Dab);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
/* Da  = Dalpha
 *
 * Db  = (-Dalpha + sqrt(3) * Dbeta) / 2
 *     = -Dalpha/2 + sqrt(3) * Dbeta / 2
 *     = -Dalpha/2 + sqrt(3)/2 * Dbeta
 *
 * Dc  = (-Dalpha - sqrt(3) * Dbeta) / 2    <-- Only change is + to -
 *     = ...
 *     = -Dalpha/2 - sqrt(3)/2 * Dbeta
 *
 * We calculate the following factors because we use them twice
 * D_factor_a = -Dalpha/2
 * D_factor_b = sqrt(3)/2 * Dbeta
 *
 */
Duty_Drst_t MCM_Inv_Clarke_Duty(Duty_Dab_t* Dab_pu)
{
  Duty_Drst_t Drst_pu;

  // D_factor_a = -Dalpha/2
  fixp30_t D_factor_a = -(Dab_pu->A >> 1);

  // D_factor_b = sqrt(3)/2 * Dbeta
  fixp30_t D_factor_b = FIXP30_mpy(FIXP30(SQRT_3_OVER_2), Dab_pu->B);

  Drst_pu.R = Dab_pu->A;
  Drst_pu.S = D_factor_a + D_factor_b;
  Drst_pu.T = D_factor_a - D_factor_b;

  return (Drst_pu);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
Duty_Drst_t MCM_Modulate(const Duty_Drst_t *pDrst_pu, const FOC_ModulationMode_e mode)
{
  /* Space Vector Modulation subtracts the average of the highest and lowest
   * duties, centering the signals in the middle of the available voltage range */
  fixp30_t Dr, Ds, Dt, Dmin, Dmax, Dcom, De;

  /* Load into local variables for efficiency */
  Dr = pDrst_pu->R;
  Ds = pDrst_pu->S;
  Dt = pDrst_pu->T;

  /* Find lowest and highest values */
  Dmin = (Dr > Ds ? Ds : Dr);
  Dmin = (Dmin > Dt ? Dt : Dmin);

  Dmax = (Dr < Ds ? Ds : Dr);
  Dmax = (Dmax < Dt ? Dt : Dmax);

  switch(mode)
  {
    case FOC_MODULATIONMODE_Sine:
      Dcom = 0;
      break;
	  
    default:
    case FOC_MODULATIONMODE_Centered:
      Dcom = (Dmin + Dmax) >> 1;
      break;
   
    case FOC_MODULATIONMODE_ShiftedCenter:
      Dcom = (Dmin + Dmax) >> 1;
      De = Dmin - Dcom - DCOMSHIFT + FIXP30(1.0f);
      if (De < 0) Dcom += De; /* add to all phases by adding to Dcom */
      Dcom += DCOMSHIFT; /* always lower zero-level by Dcomshift */
      break;
	  
    case FOC_MODULATIONMODE_MinLow:
      Dcom = Dmin + FIXP30(1.0f);
      break;
	  
    case FOC_MODULATIONMODE_MaxHigh:
      Dcom = Dmax - FIXP30(1.0f);
      break;
	  
    case FOC_MODULATIONMODE_UpDown:
      if (Dmax > -Dmin)
      {
        Dcom = Dmax - FIXP30(1.0f);
      }
      else
      {
        Dcom = Dmin + FIXP30(1.0f);
      }
      break;
  }
  Duty_Drst_t Drst_out_pu;
  /* Subtract the average from the duties */
  Drst_out_pu.R = Dr - Dcom;
  Drst_out_pu.S = Ds - Dcom;
  Drst_out_pu.T = Dt - Dcom;

  return Drst_out_pu;
}

/**
  * @brief  Applies overmodulation to the duty cycle, it should be called 
  *         during Motor Control operation
  *
  * @param  pDuty pointer to duty cycle structure.
  */
void MCM_Overmodulation(Duty_Ddq_t *pDuty)
{
   fixp30_t OVM_Gain = 0;
   fixp24_t sumQ =  pDuty->Q>>6;
   fixp24_t sumD =  pDuty->D>>6;
   fixp24_t q_duty_squared_out= FIXP_mpy(sumQ, sumQ);
   fixp24_t d_duty_squared_out= FIXP_mpy(sumD, sumD);
   fixp24_t sum_duty_sqrt = d_duty_squared_out + q_duty_squared_out ;
   fixp24_t sum_duty = FIXP24_sqrt(sum_duty_sqrt);

   if(sum_duty >= FIXP24(1.0f/SQRT_3_OVER_2))
   {
     uint16_t OVM_index = (sum_duty-FIXP24(1.0f/SQRT_3_OVER_2))>>12;
     if(OVM_index > 409)
     {
       OVM_index = 409 ;
     }
       
     OVM_Gain = OVM_Table[OVM_index] ;
     
   }
   else
   {
     OVM_Gain = 0;
   }
    
   if(OVM_Gain != 0)
   {
     pDuty->D = FIXP30_mpy(OVM_Gain ,pDuty->D);
     pDuty->Q = FIXP30_mpy(OVM_Gain ,pDuty->Q);
   }
}


/**
  * @}
  */

/**
  * @}
  */

/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
