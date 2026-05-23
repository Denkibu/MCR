/****************************************************************************/
/* 対象マイコン R8C/38A                                                     */
/* ﾌｧｲﾙ内容     AllAnalogモータドライブ・センサ基板を使用した走行プログラム	*/
/* バージョン   RMCR2020 Ver. Inv2010.c 									*/
/* 																			*/
/* 20160818	case 65, 66 chack_line= 0										*/
/* 20161005 SlopeDown_run関数追加（下り坂走行アンダーステア対策）			*/
/* 20161018 line_check関数処理変更											*/
/* 20161021	下り坂走行アルゴリズム変更										*/
/* 20161115	case 166 case 168 Slope_Handle()関数使用中止					*/
/* 20161116	st_mode到達時間変更70ms→40ms									*/
/* 20161122	st_mode到達時間70ms Tako_Angle55  B_Tako40						*/
/* 20161212	R450/R600 切替 Angle 60 → 55									*/
/* 20170825 Basic_run_power iAngle -15を越えたら切り返し					*/
/* 20170825 クランク旋回パワーバランス見直し								*/
/* 20171029	レーンチェンジ初期駆動バランス細分化							*/
/* 20171105	下り坂後輪駆動抑制												*/
/* 20171121 case11 カーブ進入ブレーキバグ対処（低速進入）					*/
/* 20180105	センサ位置変化量												*/
/* 20180829	Basic_run_power関数　アンダーステア時制御変更					*/
/* 20180908	case136 加速パワーバランス　切角による変化						*/
/* 20181004	case134～135 ブレーキ処理追加									*/
/* 20181004	クランク旋回処理変更											*/
/* 20181009	下り坂走行処理変更（SL_ST2設定）								*/
/* 20181027 下り坂処理パターン追加 174～180									*/
/* 20181027	レーンチェンジ復帰動作変更										*/
/* 20181127	エンコーダ　α技研２相カウント（位相計数モード）				*/
/* 20181130 エンコーダ　リングバッファ→2msカウント値						*/
/* 20181214 コーナリング中の駆動PWM自動調整									*/
/* 20190106	深刻なアンダーステアが発生した時の対策							*/
/* 20190108	高速Ｓ字進入時の切返し処理追加									*/
/* 20190110	坂上直線処理変更												*/
/* 20190111	高速Ｓ字切返し pattern127,137									*/
/* 20190126	レーンチェンジアルゴリズム変更(NP)								*/
/* 20190816	坂下ブレーキ時間調整可能										*/
/* 20190816	低速進入ブレーキはst_modeが1の場合のみ							*/
/* 20190816	低速進入ブレーキパワーバランス見直し							*/
/* 20190819	カーブ進入直後のパワーバランス見直し							*/
/* 21980824	坂頂上への進入と通過　脱力										*/
/* 20190828	高速カーブ進入ブレーキ処理中の切り返し処理 case 127,137			*/
/* 20191007	オールアナログセンサiSensorPattern 1,2 は使用しない				*/
/* 20191008 センサ感度設定	L2,R2 	黒色A/D値 -45
							L1,R1 	白色A/D値 +13				
							C		黒色A/D値 -20							*/
/* 20191010	レーンチェンジ進入時 st_mode変数を1にしない						*/
/* 20191010	クランク旋回方向判断 L1,R1使用									*/
/* 20191011	line_check関数確認回数変更										*/
/* 20191011	Slope_Handle関数修正											*/
/* 20191011	case 60,80 逆ハンドル停止条件変更								*/
/* 20191011	レーンチェンジ終了時 st_mode = 0								*/
/* 20191011	case 14,17 パワーバランス見直し									*/
/* 20191012	case 122,123,132,133 ハンドリング変更							*/
/* 20191012	case 174 ステアリングモータ停止									*/
/* 20191012	case 60,61,80,81 逆ハンドル調整									*/
/* 20191012	Slope_Handle関数修正											*/
/* 20191017	アナログセンサに関する確認回数設定								*/
/* 20191016	case 57,77 レーンチェンジ初期ハンドル動作 iAngle使用に変更		*/
/* 20191023	case 59,79 PWM 1/2  case 62,82 iAngleによるPWM調整				*/
/* 20191025	case 180 カーブ検出閾値変更										*/
/* 20191025	case 63, 83 C_get() を追加										*/
/* 20191026	case 122, 123, 132, 133 PWM100%調整								*/
/* 20191027	case 14, 17 脱出確認追加										*/
/* 20191116	低速進入カーブ　Cin→ ブレーキパターンに変更					*/
/* 20191116 Tako Brake 使用しない											*/
/* 20191116	case 129, 139 アンダーステアリカバリ専用に変更					*/
/* 20191128	st_mode && L1_get()	,R1_get()時 PWM 設定						*/
/* 20191128	case57,77 動作10ms (Single mode)								*/
/* 20191214	case 11 カーブ検出　L1_get(),R1_get()使用しない					*/
/* 20191214	st_mode移行時間　液晶設定										*/
/* 20191214	坂下カーブ検出処理変更											*/
/* 20191214	case 11 カーブ進入　L1,R1 A/D値液晶設定							*/
/* 20191225	中低速進入時のパワー変更										*/
/* 20200105	case 11からの中速進入ブレーキ追加								*/
/* 20200105	中低速進入処理が継続しすぎない判断追加							*/
/* 20200105	case124,125,134,135 R600時のブレーキ解除停止					*/
/* 20200215	ServoControl関数 500μs間隔で処理								*/
/* 20211021 トレースセンサ間隔45mm　コーナリング中のトレースiPHへ			*/
/* 20240807 case128, 138が継続してしまう部分を修正							*/
/* 20240915	case132 ST62に対応させるためフロントパワー調整					*/
/* 20250322 case178 barPichMaxからの減算 30に変更							*/
/* 20250322 case180 検証中													*/
/* 20250322 case124, 125, 134, 135 モータパワー調整							*/
/* 20250322 case122-126, 132-136 トルクベクタリング制御導入					*/
/*																			*/
/* Date         2021.10.21                                                	*/
/* Copyright    飯田ＯＩＤＥ長姫高校電気部　マイコンカー班              	*/
/****************************************************************************/

/*======================================*/
/* インクルード                         */
/*======================================*/
#include <stdio.h>
#include "sfr_r838a.h"                  /* R8C/38A SFRの定義ファイル    */
#include "lcd_lib.h"                	/* LCD表示用追加            	*/
#include "switch_lib.h"
#include "i2c_eeprom2015_lib.h"
#include "printf_lib.h"
#include "data_flash_lib.h"
#include "types3_beep.h"                /* ブザー追加                   */
#include "sbdata.h"

/*======================================*/
/* シンボル定義                         */
/*======================================*/
/* 定数設定 */
#define     TRC_MOTOR_CYCLE     2000  	/* 左前,右前モータPWMの周期     */
										/* 1kHz  1ms/50ns=20000			*/
										/* 2kHz  0.5ms/50ns=10000		*/
										/* 3kHz  0.333ms/50ns=6667		*/
										/* 4kHz  0.25ms/50ns=5000		*/
										/* 5kHz  0.20ms/50ns=4000		*/
										/* 10kHz 0.10ms/50ns=2000		*/
#define     TRD_MOTOR_CYCLE     2000  	/* 左後,右後,ｻｰﾎﾞﾓｰﾀPWMの周期   */
										/* 1kHz  1ms/50ns=20000			*/
										/* 2kHz  0.5ms/50ns=10000		*/
										/* 3kHz  0.333ms/50ns=6667		*/
										/* 4kHz  0.25ms/50ns=5000		*/
										/* 5kHz  0.20ms/50ns=4000		*/
										/* 10kHz 0.10ms/50ns=2000		*/
#define     F	                1       /* モータモード　フリー         */
#define     B		            0       /* モータモード　ブレーキ       */

/* マスク値設定 ×：マスクあり(無効)　○：マスク無し(有効) */
										/* 無無無左左中右右			*/
#define         MASK11111		0x1f  	/* ×××○○○○○（全部） */
#define         MASK11011		0x1b  	/* ×××○○×○○（全部） */
#define         MASK01010		0x0a  	/* ××××○×○×（全部） */
#define         MASK10101		0x15  	/* ×××○×○×○（全部） */
#define         MASK01110		0x07  	/* ××××○○○×（全部） */
#define         MASK10000		0x10  	/* ×××○××××（左外） */
#define         MASK10001		0x11  	/* ×××○×××○（左右） */
#define         MASK11000       0x18    /* ×××○○×××（左全） */
#define         MASK10011       0x13    /* ×××○××○○（左全） */
#define         MASK11001       0x19    /* ×××○○××○（左全） */
#define         MASK01000		0x08    /* ××××○×××（左内） */
#define         MASK01100		0x0c    /* ××××○○××（左内） */
#define         MASK10100       0x14    /* ×××○×○××（左中） */
#define         MASK11100       0x1c    /* ×××○○○××（左中） */
#define         MASK11110       0x1e    /* ×××○○○○×（左中） */
#define         MASK00100       0x04    /* ×××××○××（中央） */
#define         MASK01111       0x0f    /* ××××○○○○（右中） */
#define         MASK00111       0x07    /* ×××××○○○（右中） */
#define         MASK00101       0x05    /* ×××××○×○（右中） */
#define			MASK00110		0x06	/* ×××××○○×（右内）	*/
#define			MASK00010		0x02	/* ××××××○×（右内）	*/
#define			MASK00011		0x03	/* ××××××○○（右全）	*/
#define			MASK00001		0x01	/* ×××××××○（右外）	*/

#define			AD_L2			ad3		/* L2センサA/D変換値			*/
#define			AD_L1			ad0		/* L1センサA/D変換値			*/
#define			AD_C			ad1		/* CセンサA/D変換値				*/
#define			AD_R1			ad4		/* R1センサA/D変換値			*/
#define			AD_R2			ad5		/* R2センサA/D変換値			*/

/* データフラッシュ関連 */
#define     DF_SIZE             256     /* 読み書きサイズ               */
#define     DF_CHECK            0       /* データフラッシュチェック     */
#define		DF_ADsensL2			1		/* */
#define		DF_ADsensL1			2		/* */
#define		DF_ADsensC			3		/* */
#define		DF_ADsensR1			4		/* */
#define		DF_ADsensR2			5		/* */
#define		DF_iPH				6		/* */
#define		DF_iDH				7		/* */
#define		DF_data				8		/* */
#define		DF_Cin_Sens			9		/* */
#define		DF_Rear_up			10		/* */
#define		DF_iP				11		/* */
#define		DF_iD				12		/* */
#define		DF_iPL				13		/* */
#define		DF_iDL				14		/* */
#define		DF_DGsupL			15
#define		DF_DGsupH			16
#define		DF_GainL_set		17		/* */
#define		DF_EncTotal			21		/* */
#define		DF_SL_up_L			22		/* */
#define		DF_SL_dn_L			23		/* */
#define		DF_SL_bt_L			24		/* */
#define		DF_SL_up_sens		25		/* */
#define		DF_SL_dn_sens		26		/* */
#define		DF_RCS_ANG1			27		/* */
#define		DF_RCS_ANG2			28		/* */
#define		DF_RCS_ANG3			29		/* */
#define		DF_RCC_ANG1			30		/* */
#define		DF_RCC_ANG2			31		/* */
#define		DF_TAKO_ANG			32		/* */
#define		DF_R600_Fo			33		/* */
#define		DF_R600_Fi			34		/* */
#define		DF_R600_Ro			35		/* */
#define		DF_R600_Ri			36		/* */
#define		DF_R450_Fo			37		/* */
#define		DF_R450_Fi			38		/* */
#define		DF_R450_Ro			39		/* */
#define		DF_R450_Ri			40		/* */
#define		DF_CNT_s			41		/* */
#define		DF_CNT_c			42		/* */
#define		DF_CNT_RC_S			43		/* */
#define		DF_CNT_RC_C			44		/* */
#define		DF_CNT_CL			45		/* */
#define		DF_B_LCurve			46		/* */
#define		DF_B_Tako			47		/* */
#define		DF_CNT_SL_UP		48		/* */
#define		DF_CNT_SL_TOP		49		/* */
#define		DF_CNT_SL_DN		50		/* */
#define		DF_CNT_SL_BOT		51		/* */
#define		DF_start_dl_time  	52		/* */
#define		DF_CNT_SL_ST		53		/* */
#define		DF_CNT_SL_ST2		54		/* */
#define		DF_st_mode_Time		55		/* */
#define		DF_SL_BT_Brake		56		/* */
#define		DF_LC1				57		/* */
#define		DF_LC2				58		/* */
#define		DF_RCNP_ANG1		59		/* */
#define		DF_RCNP_ANG2		60		/* */
#define		DF_RCNP_ANG3		61		/* */
#define		DF_CNT_RC_NP		62		/* */


/*======================================*/
/* プロトタイプ宣言                     */
/*======================================*/
void init( void );
unsigned char sensor_inp( unsigned char mask );
unsigned char L2_get( void );
unsigned char L1_get( void );
unsigned char C_get( void );
unsigned char R1_get( void );
unsigned char R2_get( void );
void DsensUp2_Set( void );
void DsensUp2_ReSet( void );
void DsensUp3Lo_Set( void );
void DsensUp3Hi_Set( void );
void DsensUp3_ReSet( void );
signed char slope_AD_get( void );
unsigned char startbar_get( void );
unsigned char pushsw_get( void );
void motor2_r( int accele_l, int accele_r );
void motor3_r( int setsp, int accele_l, int accele_r );
void motor6_r( int setsp, int accele_l, int accele_r );
void motor2_f( int accele_l, int accele_r );
void motor3_f( int setsp, int accele_l, int accele_r );
void motor6_f( int setsp, int accele_l, int accele_r );
void motor_mode_r( int mode_l, int mode_r );
void motor_mode_f( int mode_l, int mode_r );
void servoPwmOut( int pwm );
int line_check( void );
int check_crossline( void );
int check_rightline( void );
int check_leftline( void );
void slope_sensor( unsigned char slope );
void digital_sensor( unsigned char digital );
void Basic_run_power( int angle );
void Basic_run_power_AP( int angle );
void Basic_run_power_SL_ST( int angle );
void Basic_run_power_SL_BT( int angle );
void Basic_run_power_Cin( int angle );
void CL_in_speed( void );
void RC_in_speed( unsigned char set_mode );
void Slope_Handle( void );

int getServoAngle( void );
int getBarPitch( void );
int getAnalogSensor( void );
void servoControl( void );
void servoControl2( void );
int diff_fi( int pwm );
int diff_ro( int pwm );
int diff_ri( int pwm );

int str_per( void );	//20250322追加

/*======================================*/
/* グローバル変数の宣言                 */
/*======================================*/
volatile int            pattern;                /* マイコンカー動作パターン     */
volatile int            pattern_buff;           /* 直前の動作パターン     		*/
volatile int            pattern_buff2;          /* 坂下検出前の動作パターン		*/
volatile int			st_mode;				/* 1:直線モード　0:通常			*/
volatile int			st;						/* 1:直線検出　0:通常			*/
volatile unsigned long  cnt_st;                 /* st進入後の時間計測           */
volatile unsigned long  cnt1;                   /* main内で使用                 */
volatile unsigned long  cnt_c;                  /* pattern135処理時間           */
volatile unsigned long  cnt_cc;                 /* カーブ走行継続時間           */
volatile unsigned long  cnt_Cin;                /* 中低速カーブ進入時間カウント */
volatile unsigned long  cnt_CCont;				/* 中低速カーブ進入継続時間		*/
volatile unsigned long  cnt_run;                /* スタート後の処理時間         */
volatile int			cnt_int;				/* 割込み回数カウント			*/
volatile int			cntLED;					/* 割込み回数カウントLED		*/
volatile int			cnt_dgsens;				/* デジタルセンサフィルタ回数	*/
volatile int 			line;					/* ライン検出情報				*/
volatile int 			tako2_Angle;			/* 切り返し角記憶				*/
volatile unsigned int	iTimerAD;				/* A/D割込回数カウンタ			*/
volatile unsigned char	cnt_crossline;			/* クロスライン検出回数			*/
volatile unsigned char	cnt_rightline;			/* 右ハーフライン検出回数		*/
volatile unsigned char	cnt_leftline;			/* 左ハーフライン検出回数		*/
volatile unsigned char	cnt_sl_up;				/* 上り坂検出回数				*/
volatile unsigned char	cnt_sl_dn;				/* 下り坂検出回数				*/
volatile unsigned char	cnt_sl_st;				/* 坂上直線走行回数				*/
												/* スタート時は0
												   case168終了時に1にセット
												   sl_upが1（坂上）でカーブを走行すると
												   2が代入される				*/
volatile unsigned char	cnt_sens;				/* デジタルセンサ検出回数		*/
volatile unsigned char	c_out;					/* コースアウト判定フラグ		*/
volatile unsigned char	run_start;				/* 走行開始フラグ				*/
volatile unsigned char	l_tako;					/* 左蛸壺判定フラグ				*/
volatile unsigned char	r_tako;					/* 右蛸壺判定フラグ				*/
volatile unsigned char	hs_in;					/* 高速S字進入フラグ			*/
volatile unsigned char	r6m_mode_fo;			/* R600走行モータモード			*/
volatile unsigned char	r6m_mode_fi;			/* R600走行モータモード			*/
volatile unsigned char	r6m_mode_ro;			/* R600走行モータモード			*/
volatile unsigned char	r6m_mode_ri;			/* R600走行モータモード			*/
volatile unsigned char	r4m_mode_fo;			/* R450走行モータモード			*/
volatile unsigned char	r4m_mode_fi;			/* R450走行モータモード			*/
volatile unsigned char	r4m_mode_ro;			/* R450走行モータモード			*/
volatile unsigned char	r4m_mode_ri;			/* R450走行モータモード			*/
volatile unsigned char	CL_out;					/* クランク旋回外線検出フラグ	*/
volatile unsigned char	LC_out;					/* レーンチェンジ再復帰フラグ	*/
volatile unsigned char	check_line;				/* ライン検出フラグ				*/
volatile unsigned char	check_slope;			/* 坂道検出フラグ				*/
volatile unsigned char	Trace_Gain;				/* トレースゲインフラグ			*/
volatile unsigned char	slope_down;				/* 坂道下り終わり検出フラグ		*/
volatile unsigned char	SL_Curve;				/* 坂道後のカーブ方向			*/
volatile signed char	slope_get;				/* 坂道センサ検出判定			*/
volatile signed char	sl_up;					/* 上り坂通過フラグ				*/
												/* case168で1にセット
												   case171で0にリセット			*/
volatile signed char	sl_bt;					/* 坂下通過フラグ				*/
volatile signed char	LC[10];					/* レーンチェンジ個別処理設定	*/
volatile signed char	LC_No;					/* レーンチェンジ順番記憶		*/
volatile signed char	LC_No_Sub;				/* レーンチェンジ順番記憶（仮）	*/
volatile signed char	TRB_cnt;				/* TimerRB 割り込み発生回数記憶	*/
volatile signed char	TRB_cnt_Enc;			/* TimerRB 割り込み回数Enc		*/
volatile signed char	TRB_cnt_Power;			/* TimerRB 割り込み回数RunPower	*/
volatile signed char	Slope_bar_up;			/* 坂でのバー上昇フラグ			*/
volatile signed char	rear_up;				/* 後輪浮き上がりフラグ			*/
volatile signed char	slope_run;				/* 坂道走行フラグ				*/
volatile signed char	SL_dn_dg;				/* 下り坂アンダーステアフラグ	*/
volatile signed char	CL_sens;				/* クランク左旋回確認回数		*/
volatile signed char	CR_sens;				/* クランク左旋回確認回数		*/
volatile signed char	cnt_L1Get;				/* L1_get()の確認回数			*/
volatile signed char	cnt_R1Get;				/* R1_get()の確認回数			*/
volatile signed char	Down_SP;				/* case112の走行速度			*/
		
/* エンコーダ関連 */
volatile int			iTimer1ms;				/* 1msカウント用				*/
volatile int			iTimer3;				/* 取得間隔計算用				*/
volatile int            iTimer10;               /* 10msカウント用               */
volatile int            iTimer50;               /* 取得間隔計算用           	*/
volatile int			iTimer300;				/* 取得間隔計算用				*/
volatile int			iTimer990;				/* 取得間隔計算用				*/
volatile int			iTimer1000;				/* 取得間隔計算用				*/
volatile int			iTimer1001;				/* 取得間隔計算用				*/
volatile long           lEncoderTotal;          /* 積算値保存用                 */
volatile int            iEncoderMax;            /* 10ms毎の値の最大値保存用     */
volatile int            iEncoder;               /* 1.80msのカウント値           */
volatile int   			uEncoderBuff;           /* 計算用　割り込み内で使用     */
volatile long           lEncoderLine;           /* ライン検出時の積算値     	*/
volatile long           lEncoderLine2;          /* ライン検出時の積算値(RC)    	*/
volatile long           lEncoderSL_BT;          /* 坂下検出時の積算値	    	*/
volatile long           lEncoderhalf;           /* ハーフライン検出時の積算値  	*/
volatile long           lEncoderSL;				/* 下り検出後の走行距離         */
volatile unsigned char	enc[11];				/* エンコーダカウント記憶		*/
volatile unsigned char	encNo;					/* エンコーダカウント記憶番号	*/

/*  サーボ関連 */
volatile int            iSensorBefore;          /* 前回のセンサ値保存           */
volatile signed int     iSensor_Buff;          	/* 前回のセンサ値保存 (iAD_RL)  */
volatile signed int     iSensor_Buff_R;        	/* 前回のセンサ値保存 (iAD_R)   */
volatile signed int     iSensor_Buff_L;        	/* 前回のセンサ値保存 (iAD_L)   */
volatile int            iSensorBefore_ADL1;     /* 前回のセンサ値保存           */
volatile int            iSensorBefore_ADR1;     /* 前回のセンサ値保存           */
volatile int            iServoPwm;              /* サーボＰＷＭ値               */
volatile int            iServoPwm_ADL1;			/* サーボPWM値（R1左ｵﾌｾｯﾄ）		*/
volatile int            iServoPwm_ADR1;			/* サーボPWM値（R1左ｵﾌｾｯﾄ）		*/
volatile int            iAngle0;                /* 中心時のA/D値保存            */
volatile int            iAngle0_buff;           /* 中心時のA/D値保存（バッファ）*/
volatile int			imax;					/* 右最大切角					*/
volatile int			imin;					/* 左最大切角					*/
volatile int            iSetPwm;              	/* ゲイン増幅時のＰＷＭ値       */
volatile signed int		iAngle;					/* 10ms間のステア角変化量		*/
volatile signed int		Angle_buff;				/* ステア角変化量（バッファ）	*/
volatile int			iTurn;					/* センサ差分変化量				*/
volatile signed int		iAD_RL;					/* センサ差分変化量 (1ms間)		*/
volatile signed int		iAD_RL_abs;				/* センサ差分変化量絶対値		*/
volatile signed int		iAD_R;					/* 右センサ変化量 (1ms間)		*/
volatile signed int		iAD_L;					/* 右センサ変化量 (1ms間)		*/
volatile int			Gain;					/* トレースゲインフラグ			*/
volatile int			cover_gain;				/* フロントモータステアアシスト	*/
volatile int			cover_gain_out;			/* フロントモータステアアシスト	*/
volatile int			cover_gain_in;			/* フロントモータステアアシスト	*/
volatile int			torque_vect_angle;		/* トルクベクタリング制御		*/

/* サーボ関係2 */
volatile int            iSetAngle;              /* 設定したい角度(AD値)         */
volatile int            iAngleBefore2;          /* 前回の角度保存               */
volatile int            iServoPwm2;             /* サーボＰＷＭ値               */

/* センサ関連 */
volatile int            iSensorPattern;         /* センサ状態保持用             */
volatile int			AD_SL;					/* 坂道アナログセンサA/D値		*/
volatile int			AD_SL0;					/* スタート時坂道アナログA/D値 	*/
volatile int			AD_SL_OFF;				/* 坂道センサ消灯時のA/D値		*/
volatile int			AD_SL_ON;				/* 坂道センサ点灯時のA/D値		*/
volatile int			AD_SL_P;				/* 坂道センサ変調後のA/D値		*/
volatile int			AD_b[4];				/* ボリュームA/D変換値保存		*/
volatile int			AD_b_avg;				/* ボリュームA/D変換値平均		*/
volatile int			DG_sup;					/* デジタルセンサ補正フラグ		*/
volatile int			DGsup_L;				/* デジタルセンサ補正値(L)		*/
volatile int			DGsup_H;				/* デジタルセンサ補正値(H)		*/
volatile int			AD_OFF_L2;				/* 消灯時L2センサA/D値			*/
volatile int			AD_OFF_C;				/* 消灯時CセンサA/D値			*/
volatile int			AD_OFF_R2;				/* 消灯時R2センサA/D値			*/
volatile int			AD_ON_L2;				/* 点灯時L2センサA/D値			*/
volatile int			AD_ON_C;				/* 点灯時CセンサA/D値			*/
volatile int			AD_ON_R2;				/* 点灯時R2センサA/D値			*/
volatile int			AD_P_L2;				/* 変調後L2センサA/D値			*/
volatile int			AD_P_C;					/* 変調後CセンサA/D値			*/
volatile int			AD_P_R2;				/* 変調後R2センサA/D値			*/
volatile int			AD_P_L2_buff;			/* 変調後L2センサA/D値バッファ	*/
volatile int			AD_P_C_buff;			/* 変調後CセンサA/D値バッファ	*/
volatile int			AD_P_C_buff2;			/* 変調後CセンサA/D値バッファ2	*/
volatile int			AD_P_R2_buff;			/* 変調後R2センサA/D値バッファ	*/
volatile unsigned char	dgsens[4];				/* デジタルセンサ反応記憶		*/
volatile unsigned char	dgsensON;				/* デジタルセンサON情報			*/
volatile unsigned char	dgsensOFF;				/* デジタルセンサOFF情報		*/
volatile unsigned char 	L2_data;				/* L2センサデジタル値			*/
volatile unsigned char 	L1_data;				/* L1センサデジタル値			*/
volatile unsigned char 	C_data;					/* C センサデジタル値			*/
volatile unsigned char 	R1_data;				/* R1センサデジタル値			*/
volatile unsigned char 	R2_data;				/* R2センサデジタル値			*/
volatile unsigned char	iTimer_digi;			/* デジタルセンサ点滅制御		*/
volatile unsigned char	BarPitch;				/* 坂道センサA/D値				*/
volatile unsigned char	BarPitch_Max;			/* 坂道センサA/D最大値記憶		*/
volatile unsigned char	DsensL2;				/* L2センサデジタル閾値			*/
volatile unsigned char	DsensL1;				/* L1センサデジタル閾値			*/
volatile unsigned char	DsensC;					/* Cセンサデジタル閾値			*/
volatile unsigned char	DsensR1;				/* R1センサデジタル閾値			*/
volatile unsigned char	DsensR2;				/* R2センサデジタル閾値			*/
volatile char			Sens_Timer;				/* iAD_RL計算用タイマー			*/


/* データフラッシュ関連 */
volatile char			data_buff[ DF_SIZE ];   /* 一時保存エリア               */

/* データ保存関連 */
volatile int            saveIndex;              /* 保存インデックス             */
volatile int            saveSendIndex;          /* 送信インデックス             */
volatile int            saveFlag;               /* 保存フラグ                   */
volatile signed char    saveData[16];           /* 一時保存エリア               */
volatile char			data_lost;				/* 保存失敗データ数				*/

/* TRCレジスタのバッファ */
volatile unsigned int   trcgrb_buff;            /* TRCGRBのバッファ             */
volatile unsigned int   trcgrd_buff;            /* TRCGRDのバッファ             */

/* モータドライブ基板TypeS Ver.3上のLED、ディップスイッチ制御 */
volatile unsigned char  types_led;              /* LED値設定                    */
volatile unsigned char  types_dipsw;            /* ディップスイッチ値保存       */

/* 基本走行関連 */
volatile long				EncStop;
volatile signed int 		i;
volatile int				k;
volatile int				l;
volatile int				lcd_bank = 1;
volatile int				lcd_pattern = 0;
volatile int				iTurn_in;
volatile int				adad;
volatile signed int			iAngle_In;			/* クランク切角100超時のiAngle	*/
volatile int				iAngle_max;			/* 低速進入時のiAngle最大値		*/
volatile int				Speed_Before;		/* */
volatile int				Speed_Now;			/* */
volatile int				Angle_Before;		/* */
volatile int				Angle_Now;			/* */
volatile int				R;
volatile unsigned char		b;
volatile unsigned char		cnt_dgL_check;
volatile unsigned char		cnt_dgR_check;
volatile unsigned char		cnt_dg_check;
volatile unsigned char		RC_speed;
volatile unsigned char		clank_out;
volatile unsigned char		s_in;
volatile unsigned char		c_accel;
volatile unsigned char		Center_Set;			/* レーンチェンジ復帰中心補足フラグ */
volatile unsigned char		R600_Fo;
volatile unsigned char		R600_Fi;
volatile unsigned char		R600_Ro;
volatile unsigned char		R600_Ri;
volatile unsigned char		R450_Fo;
volatile unsigned char		R450_Fi;
volatile unsigned char		R450_Ro;
volatile unsigned char		R450_Ri;
volatile unsigned char		AutoPower;
volatile unsigned char		PowerSet;
volatile unsigned char		SP_Control_F;
volatile unsigned char		SP_Control_R;
volatile unsigned char		CinPower;
volatile unsigned char		CinPower_Now;
volatile unsigned char		CinPower_max;
volatile unsigned char		move = 0;


/* 内輪差値計算用 */

volatile const revolution_difference_fi[] = {
    100, 97, 95, 92, 90, 
    87, 85, 82, 80, 77, 
    75, 73, 71, 68, 66, 
    64, 62, 60, 58, 56, 
    54, 52, 50, 49, 47, 
    45, 43, 42, 40, 38, 
    37, 35, 34, 32, 31, 
    29, 30, 29, 29, 29, 
    29, 28, 28, 28, 28, 
    27 };

volatile const revolution_difference_ro[] = {
    100, 100, 100, 100, 100, 
    99, 99, 99, 98, 98, 
    98, 97, 97, 96, 95, 
    95, 94, 93, 93, 92, 
    91, 90, 89, 88, 87, 
    86, 85, 84, 83, 82, 
    81, 80, 79, 78, 77, 
    75, 74, 73, 72, 70, 
    69, 68, 66, 65, 64, 
    62 };

volatile const revolution_difference_ri[] = {
    100, 97, 94, 91, 88, 
    85, 82, 79, 76, 73, 
    70, 67, 64, 61, 58, 
    55, 52, 49, 46, 43, 
    40, 37, 34, 31, 28, 
    25, 28, 28, 27, 27, 
    26, 26, 25, 25, 24, 
    23, 23, 22, 22, 21, 
    21, 20, 20, 19, 19, 
    18 };


// 2012測定データ
/*
volatile const revolution_difference_fi[] = {			
    100, 97, 94, 91, 89, 			
    86, 83, 81, 78, 75, 			
    73, 71, 69, 68, 67, 			
    66, 65, 64, 63, 62, 			
    61, 60, 59, 58, 57, 			
    56, 55, 54, 53, 53, 			
    52, 51, 50, 49, 49, 			
    48, 47, 46, 46, 45, 			
    44, 44, 43, 43, 42, 			
    41 };			

volatile const revolution_difference_ro[] = {			
    100, 100, 100, 100, 100, 			
    99, 99, 99, 98, 98, 			
    97, 97, 96, 96, 95, 			
    94, 94, 93, 92, 91, 			
    90, 89, 88, 87, 86, 			
    85, 84, 83, 82, 81, 			
    80, 78, 77, 76, 75, 			
    73, 72, 71, 70, 69, 			
    68, 68, 67, 66, 65, 			
    65 };			

volatile const revolution_difference_ri[] = {			
    100, 97, 93, 90, 87, 			
    83, 80, 77, 74, 70, 			
    69, 67, 65, 64, 62, 			
    61, 59, 58, 56, 55, 			
    53, 52, 50, 49, 47, 			
    46, 44, 43, 41, 40, 			
    39, 38, 37, 36, 35, 			
    34, 33, 32, 31, 31, 			
    30, 29, 28, 27, 26, 			
    25 };
*/

/************************************************************************/
/* メインプログラム                                                     */
/************************************************************************/
void main( void )
{
    /* マイコン機能の初期化 */
    init();                             		/* 初期化                       */
	initI2CEeprom();							/* EEP-ROM初期設定      		*/
	init_uart0_printf( SPEED_38400 );    		/* UART0とprintf関連の初期化    */
    asm(" fset I ");                    		/* 全体の割り込み許可           */
	initLcd();                          		/* LCD初期化                	*/
	initSwitch();								/* スイッチ初期化				*/	
    initBeepS();                        		/* ブザー関連処理               */
	
	/* data-flashのチェック */
	readDataFlash( 0x3400, data_buff, DF_SIZE );

    if( data_buff[DF_CHECK] != 0x15 ) {
        data_buff[DF_CHECK] = 0x15;
		data_buff[DF_ADsensL2] = 170;
		data_buff[DF_ADsensL1] = 170;
		data_buff[DF_ADsensC]  = 130;
		data_buff[DF_ADsensR1] = 170;
		data_buff[DF_ADsensR2] = 170;
		data_buff[DF_iPH]      =  16;
		data_buff[DF_iDH]      =  14;
		data_buff[DF_data] 	   =  70;		
		data_buff[DF_Cin_Sens] = 235;
		data_buff[DF_Rear_up]  =  15;
		data_buff[DF_iP] =   42;
		data_buff[DF_iD] =   22;
		data_buff[DF_iPL] =  28;
		data_buff[DF_iDL] =  8;
		data_buff[DF_DGsupL] = 30;
		data_buff[DF_DGsupH] = 55;
		data_buff[DF_GainL_set] = 10;
		data_buff[DF_EncTotal] = 65;
		data_buff[DF_SL_up_L] = 110;
		data_buff[DF_SL_dn_L] =  40;
		data_buff[DF_SL_bt_L] = 130;
		data_buff[DF_SL_up_sens] =  15;
		data_buff[DF_SL_dn_sens] = -10;
		data_buff[DF_RCS_ANG1] =  60;
		data_buff[DF_RCS_ANG2] =  30;
		data_buff[DF_RCS_ANG3] = -10;
		data_buff[DF_RCC_ANG1] =  70;
		data_buff[DF_RCC_ANG2] =  20;
		data_buff[DF_RCNP_ANG1] = 40;
		data_buff[DF_RCNP_ANG2] = 10;
		data_buff[DF_RCNP_ANG3] = -85;
		data_buff[DF_TAKO_ANG] = 100;
		data_buff[DF_R600_Fo] = 99;
		data_buff[DF_R600_Fi] = 129;
		data_buff[DF_R600_Ro] = 109;
		data_buff[DF_R600_Ri] = 130;
		data_buff[DF_R450_Fo] = 99;
		data_buff[DF_R450_Fi] = 99;
		data_buff[DF_R450_Ro] = 109;
		data_buff[DF_R450_Ri] = 100;
		data_buff[DF_CNT_s] = 55;
		data_buff[DF_CNT_c] = 50;
		data_buff[DF_CNT_RC_S] = 48;
		data_buff[DF_CNT_RC_C] = 43;
		data_buff[DF_CNT_RC_NP] = 55;
		data_buff[DF_CNT_CL] = 37;
		data_buff[DF_B_LCurve] = 38;
		data_buff[DF_B_Tako] = 50;
		data_buff[DF_CNT_SL_UP] = 50;
		data_buff[DF_CNT_SL_TOP] = 34;
		data_buff[DF_CNT_SL_DN] = 50;
		data_buff[DF_CNT_SL_BOT] = 47;
		data_buff[DF_start_dl_time] = 2;
		data_buff[DF_CNT_SL_ST] = 47;
		data_buff[DF_CNT_SL_ST2] = 43;
		data_buff[DF_st_mode_Time] = 70;
		data_buff[DF_SL_BT_Brake] = 0;
		data_buff[DF_LC1] = 0x00;
		data_buff[DF_LC2] = 0x00;
	}

    /* マイコンカーの状態初期化 */
    motor_mode_f( B, B );
    motor_mode_r( B, B );
	motor2_f( 0, 0 );
    motor2_r( 0, 0 );
    servoPwmOut( 0 );
    setBeepPatternS( 0x8000 );
	
	k = 0;
	st = 0;
	c_out = 0;
	iTimer1ms = 0;
	iTimer3 = 0;
	iTimer10 = 0;
	iTimer50 = 0;
	iTimer300 = 0;
	iTimer990 = 0;
	iTimer1000 = 0;
	iTimer1001 = 0;
	iTimer_digi = 0;
	iTimerAD = 0;
	encNo = 0;
    lEncoderTotal = 1400;
	lEncoderSL_BT = 2000;
    iEncoderMax = 0;
    iEncoder = 0;
    uEncoderBuff = 0;
	lEncoderSL = 0;
	iSensorPattern = 5;
	Angle_buff = getServoAngle();
	
	cnt_dgL_check = 0;
	cnt_dgR_check = 0;
	cnt_dg_check = 0;
	cnt_sl_up = 0;
	cnt_sl_dn = 0;
	cnt_sl_st = 0;					//20151031
	cnt_sens = 0;
	l_tako = 0;
	r_tako = 0;
	hs_in = 0;
	cntLED = 0;
	cnt_dgsens = 0;
	data_lost = 0;
	clank_out = 0;
	check_line = 0;
	check_slope = 0;
	Trace_Gain = 0;
	slope_down = 0;
	CL_out = 0;
	LC_out = 0;
	sl_up = 0;
	DG_sup = 1;
	BarPitch_Max = 0;
	LC_No = 0;
	LC_No_Sub = 0;
	LC[0] = 1;
	R = 450;
	Slope_bar_up = 0;
	rear_up = 0;
	slope_run = 0;
	SL_dn_dg = 0;
	SL_Curve = 0;
	CL_sens = CR_sens = 0;
	iAngle_max = 0;
	
	pattern = 0;
    cnt1 = 0;
	slope_sensor( 0 );
	digital_sensor( 0 );

	/* スタート時、スイッチが押されていればデータ転送モード */
    if( pushsw_get() ) {
        pattern = 241;
        cnt1 = 0;
    }
	
	while( 1 ) {
	
	///////////////////////////////////////////////////////////////////////////
	// 無限ループがループするたびに実行する処理 ///////////////////////////////
	///////////////////////////////////////////////////////////////////////////
	
    I2CEepromProcess();                 /* I2C EEP-ROM保存処理          */
	
	/* 坂下走行フラグリセット処理 */
	
	if( sl_bt && (( lEncoderTotal- lEncoderSL_BT ) >= 2000 ) ) { 
		
		DsensUp3_ReSet();
		
		sl_bt = 0;
	}
	
	digital_sensor( 1 );
	
	/* ラインの検出と処理分岐 */
	
	if( check_line ){	
																		
		switch(	line_check() ){											
			case 1:					/* クロスライン検出時の分岐 */
				line = 0;
				st_mode = 0;
				cnt_st = 0;	
				DG_sup = 1;
				pattern_buff = pattern;							
				pattern = 21;											
				break;												
																		
			case 2:					/* 右ハーフライン検出時の分岐 */	
				line = 0;	
				//st_mode = 0;
				cnt_st = 0;	
				DG_sup = 1;
				pattern_buff = pattern;
				pattern = 51;											
				break;												
																	
			case 3:					/* 左ハーフライン検出時の分岐 */
				line = 0;	
				//st_mode = 0;
				cnt_st = 0;	
				DG_sup = 1;
				pattern_buff = pattern;	
				pattern = 71;										
				break;												
																	
			default:												
				break;												
		}																
	}
	
	/* 坂道センサの検出確認と分岐 */
	
	if( check_slope ){
		
		if( !sl_bt ){	
		
			switch( slope_get ){
				case 1:
					st_mode = 0;
					cnt_st = 0;	
					lEncoderLine = lEncoderTotal;
					DG_sup = 1;
					BarPitch_Max = 0;
					Slope_bar_up = 1;
					slope_run = 1;
					SL_Curve = 0;
					pattern = 161;
	            	break;
				case -1:
					//if( pattern == 112 ){
						st_mode = 0;
						cnt_st = 0;	
						DG_sup = 1;
						slope_run = 1;
						pattern = 171;
					//}
	           		break;
				default:
					break;
			}
		}
	}
	
	/* 後輪浮き上がり検知 */
	
	if( getBarPitch() >= data_buff[DF_Rear_up] &&  run_start 
			&& pattern != 161 && pattern != 162 && pattern != 163
			&& pattern != 176 && pattern != 177 && pattern != 178 && pattern != 179 ){
		rear_up = 1;
		
	}else{
		rear_up = 0;
	}
	
	/* st の検出処理 */
	
	i = getServoAngle();
	
	if( i > -10 && i < 10 ){
		st = 1;
	}else{
		st = 0;
		cnt_st = 0;
	}
	
	if( cnt_st >= data_buff[DF_st_mode_Time]/*35 40/*70*/ ){
		st_mode = 1;
		//l_tako = 0;
		//r_tako = 0;
		
	}else if( cnt_st >= 30 && l_tako != 3 ){
		l_tako = 0;
	
	}else if( cnt_st >= 30 && r_tako != 3 ){
		r_tako = 0;
	}
	
	/* コースアウトの判定と処理分岐 */
	
	if( cnt_run >= 500 && c_out == 1 ){
		pattern = 201;
	}
	
	switch( pattern ) {					/*------------------------------*/
	
	///////////////////////////////////////////////////////////////////////////
	// pattern変数による処理の分岐 ////////////////////////////////////////////
	///////////////////////////////////////////////////////////////////////////
	
	case 0:
		/* EEPROM 初期化　スイッチ入力待ち */
		
		switch( lcd_bank ){
			case 1:							// lcd_bank case 1
				// センサ調整　
    			if( cnt1 >= 300 && getSwFlag(SW_4) ) {
					
					LC[1] = (data_buff[DF_LC1]     ) & 0x03;
					LC[2] = (data_buff[DF_LC1] >> 2) & 0x03;
					LC[3] = (data_buff[DF_LC1] >> 4) & 0x03;
					LC[4] = (data_buff[DF_LC1] >> 6) & 0x03;
					LC[5] = (data_buff[DF_LC2]     ) & 0x03;
					LC[6] = (data_buff[DF_LC2] >> 2) & 0x03;
					LC[7] = (data_buff[DF_LC2] >> 4) & 0x03;
					LC[8] = (data_buff[DF_LC2] >> 6) & 0x03;
					
					lcd_bank++;
					lcd_pattern = 0;
        			setBeepPatternS( 0xa000 );
					cnt1 = 0;
					break;
				}
    			if( getSwFlag(SW_3) ) {
        			lcd_pattern++;
					if( lcd_pattern == 13 ){
						iSensorPattern = 0;
					}
        			if( lcd_pattern == 16 ) {
						
						LC[1] = (data_buff[DF_LC1]     ) & 0x03;
						LC[2] = (data_buff[DF_LC1] >> 2) & 0x03;
						LC[3] = (data_buff[DF_LC1] >> 4) & 0x03;
						LC[4] = (data_buff[DF_LC1] >> 6) & 0x03;
						LC[5] = (data_buff[DF_LC2]     ) & 0x03;
						LC[6] = (data_buff[DF_LC2] >> 2) & 0x03;
						LC[7] = (data_buff[DF_LC2] >> 4) & 0x03;
						LC[8] = (data_buff[DF_LC2] >> 6) & 0x03;
						
						lcd_bank++;
						lcd_pattern = 0;
						setBeepPatternS( 0xa800 );
					}
    			}
    			if( getSwFlag(SW_2) ) {
        			lcd_pattern--;
        			if( lcd_pattern == -1 ) lcd_pattern = 15;
    			}
				
    			switch( lcd_pattern ) {
				
				case 0:
					/* センサデジタル動作スレッショルド設定 L2 */
							servoPwmOut( 0 );
							k = data_buff[DF_ADsensL2];
        					if( getSwFlag(SW_1) ) {
            					k++;
            					if( k > 255 ) k = 255;
        					}
        					if( getSwFlag(SW_0) ) {
            					k--;
            					if( k < 0 ) k = 0;
        					}
							DsensL2 = data_buff[DF_ADsensL2] = k;
							
							lcdPosition( 0, 0);
        					lcdPrintf( "AD_L2=%3d th=%3d", ad3>>2 , k );
							lcdPosition( 0, 1 );
							lcdPrintf( "Digi=%1d   (%4d) ", L2_get(), (AD_L2>>2) - k );
							
							break;				// lcd_pattern case 0 break
				
				case 1:
					/* センサデジタル動作スレッショルド設定 R2 */
							servoPwmOut( 0 );
							k = data_buff[DF_ADsensR2];
        					if( getSwFlag(SW_1) ) {
            					k++;
            					if( k > 255 ) k = 255;
        					}
        					if( getSwFlag(SW_0) ) {
            					k--;
            					if( k < 0 ) k = 0;
        					}
							DsensR2 = data_buff[DF_ADsensR2] = k;
							
							lcdPosition( 0, 0);
        					lcdPrintf( "AD_R2=%3d th=%3d", ad5>>2 , k );
							lcdPosition( 0, 1 );
							lcdPrintf( "Digi=%1d   (%4d) ", R2_get(), (AD_R2>>2) - k );
							break;				// lcd_pattern case 1 break
				
				case 2:
					/* センサデジタル動作スレッショルド設定 L1 */
							servoPwmOut( 0 );
							k = data_buff[DF_ADsensL1];
        					if( getSwFlag(SW_1) ) {
            					k++;
            					if( k > 255 ) k = 255;
        					}
        					if( getSwFlag(SW_0) ) {
            					k--;
            					if( k < 0 ) k = 0;
        					}
							DsensL1 = data_buff[DF_ADsensL1] = k;
							
							lcdPosition( 0, 0);
        					lcdPrintf( "AD_L1=%3d th=%3d", (AD_L1>>2) , k );
							lcdPosition( 0, 1 );
							lcdPrintf( "Digi=%1d   (%4d) ", L1_get(), k - (AD_L1>>2) );
							break;				// lcd_pattern case 2 break
				
				case 3:
					/* センサデジタル動作スレッショルド設定 R1 */
							servoPwmOut( 0 );
							k = data_buff[DF_ADsensR1];
        					if( getSwFlag(SW_1) ) {
            					k++;
            					if( k > 255 ) k = 255;
        					}
        					if( getSwFlag(SW_0) ) {
            					k--;
            					if( k < 0 ) k = 0;
        					}
							DsensR1 = data_buff[DF_ADsensR1] = k;
							
							lcdPosition( 0, 0);
        					lcdPrintf( "AD_R1=%3d th=%3d", (AD_R1>>2) , k );
							lcdPosition( 0, 1 );
							lcdPrintf( "Digi=%1d   (%4d) ", R1_get(), k - (AD_R1>>2) );
							break;				// lcd_pattern case 3 break
				
				case 4:
					/* センサデジタル動作スレッショルド設定 C */
							servoPwmOut( 0 );
							k = data_buff[DF_ADsensC];
        					if( getSwFlag(SW_1) ) {
            					k++;
            					if( k > 255 ) k = 255;
        					}
        					if( getSwFlag(SW_0) ) {
            					k--;
            					if( k < 0 ) k = 0;
        					}
							DsensC = data_buff[DF_ADsensC] = k;
							
							lcdPosition( 0, 0);
        					lcdPrintf( "AD_C =%3d th=%3d", ad1>>2 , k );
							lcdPosition( 0, 1 );
							lcdPrintf( "Digi=%1d   (%4d) ", C_get(), (AD_C>>2) - k );
							
							break;				// lcd_pattern case 4 break		
							
				case 5:
					/* ラインセンサ動作確認 */
							servoPwmOut( 0 );
							lcdPosition( 0, 0);
							lcdPrintf( "Digital=%1d%1d%1d%1d%1d   ",
								L2_get(),L1_get(),C_get(),R1_get(),R2_get() );
							lcdPosition( 0, 1 );
							//lcdPrintf( "L= %4d  R= %4d", AD_L, AD_R );
							lcdPrintf( "iAD_RL = %3d    ", iAD_RL );
							
							break; 	// lcd_pattern case 5 break
				
				case 6:
        			/* サーボiP値調整 */
					k = data_buff[DF_iP];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_iP] = k;
					servoPwmOut( iServoPwm );

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "iP = %3d      %2d", k,iSensorPattern );
					lcdPosition( 0, 1 );
					lcdPrintf( "SPWM=%3d  Gain=%1d",(signed char)saveData[13], Gain );
				
					break;				// lcd_pattern case 6 break
		
				case 7:
        			/* サーボiD値調整 */
					k = data_buff[DF_iD];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 255 ) k = 255;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_iD] = k;
					servoPwmOut( iServoPwm );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "iD = %3d      %2d", k,iSensorPattern );
					lcdPosition( 0, 1 );
					lcdPrintf( "SPWM=%3d  Gain=%1d",(signed char)saveData[13], Gain );
					break;				// lcd_pattern case 7 break
			
				case 8:
        			/* サーボiP値調整（弱） */
					k = data_buff[DF_iPL];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_iPL] = k;
					servoPwmOut( iServoPwm );

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "iPL = %3d     %2d", k,iSensorPattern );
					lcdPosition( 0, 1 );
					lcdPrintf( "SPWM=%3d  Gain=%1d",(signed char)saveData[13], Gain );
				
					break;				// lcd_pattern case 8 break
		
				case 9:
       		 		/* サーボiD値調整（弱） */
					Trace_Gain = 0;
					
					k = data_buff[DF_iDL];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 255 ) k = 255;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_iDL] = k;
					servoPwmOut( iServoPwm );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "iDL = %3d     %2d", k,iSensorPattern );
					lcdPosition( 0, 1 );
					lcdPrintf( "SPWM=%3d  Gain=%1d",(signed char)saveData[13], Gain );
					
					break;				// lcd_pattern case 9 break
				
				case 10:
        			/* サーボiP値調整（強） */
					Trace_Gain = 1;
					
					k = data_buff[DF_iPH];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_iPH] = k;
					servoPwmOut( iServoPwm );

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "iPH = %3d     %2d", k,iSensorPattern );
					lcdPosition( 0, 1 );
					lcdPrintf( "SPWM=%3d  Gain=%1d",(signed char)saveData[13], Gain );
				
					break;				// lcd_pattern case 10 break
		
				case 11:
       		 		/* サーボiD値調整（強） */
					k = data_buff[DF_iDH];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 255 ) k = 255;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_iDH] = k;
					servoPwmOut( iServoPwm );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "iDH = %3d     %2d", k,iSensorPattern );
					lcdPosition( 0, 1 );
					lcdPrintf( "SPWM=%3d  Gain=%1d",(signed char)saveData[13], Gain );
					
					break;				// lcd_pattern case 11 break
				
				case 12:
       		 		/* デジタルセンサ補正値設定(L) */
					k = data_buff[DF_DGsupL];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_DGsupL] = k;
					DGsup_L = k;
					servoPwmOut( 0/*iServoPwm*/ );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "DGsup_Lset = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "iServoPwm = %4d",iServoPwm );
					
					break;				// lcd_pattern case 12 break
				
				case 13:
       		 		/* デジタルセンサ補正値設定(H) */
					k = data_buff[DF_DGsupH];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_DGsupH] = k;
					DGsup_H = k;
					servoPwmOut( 0/*iServoPwm*/ );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "DGsup_Hset = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "iServoPwm = %4d",iServoPwm );
					
					break;				// lcd_pattern case 13 break
				
				case 14:
        			/* サーボ弱ゲイン閾値調整 */
					k = (signed char)data_buff[DF_GainL_set];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 100 ) k = 100;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < -100 ) k = -100;
        			}
        			data_buff[DF_GainL_set] = k;
					servoPwmOut( 0/*iServoPwm*/ );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "GainL_set = %3d ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "iServoPwm = %4d",iServoPwm );
					
					break;				// lcd_pattern case 14 break
				
				case 15:
        			/* st_mode 移行時間 */
					k = data_buff[DF_data];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 255 ) k = 255;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_data] = k;
					servoPwmOut( 0 );

        			/* LCD処理 */
					lcdPosition( 0, 0 );
        			lcdPrintf( "data = %3d      ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "ADL%4d  ADR%4d",AD_L1>>2,AD_R1>>2 );
					
					break;					// lcd_pattern case 15 break
				}							// lcd_pattern
					
				break;						// lcd_bank case 1 break
		
			case 2:							// lcd_bank case 2
				// 走行設定　
    			if( cnt1 >= 300 && getSwFlag(SW_4) ) {
								
					lcd_bank++;
					lcd_pattern = 0;
        			setBeepPatternS( 0xa000 );
					cnt1 = 0;
					break;
				}
    			if( getSwFlag(SW_3) ) {
        			lcd_pattern++;
        			if( lcd_pattern == 17 ) {
										   
						lcd_bank++;
						lcd_pattern = 0;
						setBeepPatternS( 0xa800 );
					}
    			}
    			if( getSwFlag(SW_2) ) {
        			lcd_pattern--;
        			if( lcd_pattern == -1 ) lcd_pattern = 16;
    			}
				
    			switch( lcd_pattern ) {
		
				case 0:
        			/* 走行停止カウント数設定 */
					servoPwmOut( 0 );
					k = data_buff[DF_EncTotal];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 100 ) k = 100;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_EncTotal] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "EncTotal = %3d  ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Encorder:%2d  %3d",iEncoder, lEncoderTotal );
					break;
			
				case 1:
					/* 上り坂長さ設定 */
					k = data_buff[DF_SL_up_L];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_SL_up_L] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "SL_up_L = %3d   ", k );
					lcdPosition( 0, 1 );
              	   /* 0123456789a..ef 1行16文字 */
					lcdPrintf( "Slope AD = %4d ", getBarPitch() );
					break;
		
				case 2:
					/* 下り坂長さ設定 */
					k = data_buff[DF_SL_dn_L];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_SL_dn_L] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "SL_dn_L = %3d   ", k );
					lcdPosition( 0, 1 );
              	   /* 0123456789a..ef 1行16文字 */
					lcdPrintf( "Slope AD = %4d ", getBarPitch() );
					break;
				
				case 3:
					/* 坂下長さ設定 */
					k = data_buff[DF_SL_bt_L];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_SL_bt_L] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "SL_bt_L = %3d   ", k );
					lcdPosition( 0, 1 );
              	   /* 0123456789a..ef 1行16文字 */
					lcdPrintf( "Slope AD = %4d ", getBarPitch() );
					break;
					
				case 4:
        			/* 上り坂検出AD値設定 */
					k = data_buff[DF_SL_up_sens];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 110 ) k = 110;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_SL_up_sens] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "SL_up_sens = %3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "Slope_AD = %3d  ", getBarPitch() );
					break;
			
				case 5:
        			/* 下り坂検出AD値設定 */
					k = (signed char)data_buff[DF_SL_dn_sens];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 0 ) k = 0;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < -100 ) k = -100;
        			}
        			data_buff[DF_SL_dn_sens] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "SL_dn_sens = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Slope_AD = %3d  ", getBarPitch() );
					break;
			
				case 6:
        			/* 後輪浮き上がり検出AD値設定 */
					k = data_buff[DF_Rear_up];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 99 ) k = 99;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_Rear_up] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "Rear_up_sens=%3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Slope_AD = %3d  ", getBarPitch() );
					break;
				
				case 7:
        			/* カーブ検出AD値設定 */
					k = data_buff[DF_Cin_Sens];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 255 ) k = 255;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_Cin_Sens] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "Cin_sens = %3d  ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "ADL%4d  ADR%4d",AD_L1>>2,AD_R1>>2 );
					break;
				
				case 8:
        			/* st_mode判定時間設定 */
					k = data_buff[DF_st_mode_Time];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 255 ) k = 255;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_st_mode_Time] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "st_mode Time=%3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "ADL%4d  ADR%4d",AD_L1>>2,AD_R1>>2 );
					break;
			
				case 9:
        			/* レーンチェンジ初期切角調整（単独） */
					k = (signed char)data_buff[DF_RCS_ANG1];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 120 ) k = 120;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_RCS_ANG1] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "RC_S_Angle1= %3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
		
				case 10:
					/* レーンチェンジ中間切り角調整（単独） */
					k = (signed char)data_buff[DF_RCS_ANG2];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 120 ) k = 120;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < -120 ) k = -120;
        			}
        			data_buff[DF_RCS_ANG2] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "RC_S_Angle2= %3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 11:
					/* レーンチェンジ引き戻し角度調整（単独） */
					k = (signed char)data_buff[DF_RCS_ANG3];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 0 ) k = 0;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < -120 ) k = -120;
        			}
        			data_buff[DF_RCS_ANG3] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "RC_S_Angle3= %3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 12:
        			/* レーンチェンジ初期切角調整（連続） */
					k = (signed char)data_buff[DF_RCC_ANG1];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 120 ) k = 120;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_RCC_ANG1] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "RC_C_Angle1= %3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 13:
					/* レーンチェンジ中間切り角調整（連続） */
					k = (signed char)data_buff[DF_RCC_ANG2];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 120 ) k = 120;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < -120 ) k = -120;
        			}
        			data_buff[DF_RCC_ANG2] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "RC_C_Angle2= %3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 14:
        			/* レーンチェンジ初期切角調整（ポールなし） */
					k = (signed char)data_buff[DF_RCNP_ANG1];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 120 ) k = 120;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_RCNP_ANG1] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "RC_NP_Angle1=%3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
		
				case 15:
					/* レーンチェンジ中間切り角調整（ポールなし） */
					k = (signed char)data_buff[DF_RCNP_ANG2];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 120 ) k = 120;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < -120 ) k = -120;
        			}
        			data_buff[DF_RCNP_ANG2] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "RC_NP_Angle2=%3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 16:
					/* レーンチェンジ引き戻し角度調整（ポールなし） */
					k = (signed char)data_buff[DF_RCNP_ANG3];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 0 ) k = 0;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < -120 ) k = -120;
        			}
        			data_buff[DF_RCNP_ANG3] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "RC_NP_Angle3=%3d", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				}							// lcd_pattern
					
				break;						// lcd_bank case 2 break
				
			case 3:							// lcd_bank case 3
				// レーンチェンジ通過モード個別設定　
    			if( cnt1 >= 300 && getSwFlag(SW_4) ) {
					
					data_buff[DF_LC1] = LC[1] | LC[2] << 2 | LC[3] << 4 | LC[4] << 6;
					data_buff[DF_LC2] = LC[5] | LC[6] << 2 | LC[7] << 4 | LC[8] << 6;
								
					lcd_bank++;
					lcd_pattern = 0;
        			setBeepPatternS( 0xa000 );
					cnt1 = 0;
					break;
				}
    			if( getSwFlag(SW_3) ) {
        			lcd_pattern++;
        			if( lcd_pattern == 8 ) {
						
						data_buff[DF_LC1] = LC[1] | LC[2] << 2 | LC[3] << 4 | LC[4] << 6;
						data_buff[DF_LC2] = LC[5] | LC[6] << 2 | LC[7] << 4 | LC[8] << 6;
										   
						lcd_bank++;
						lcd_pattern = 0;
						setBeepPatternS( 0xa800 );
					}
    			}
    			if( getSwFlag(SW_2) ) {
        			lcd_pattern--;
        			if( lcd_pattern == -1 ) lcd_pattern = 7;
    			}
				
    			switch( lcd_pattern ) {
		
				case 0:
					/* LC1（１回目レーンチェンジ）制御設定 */
					k = LC[1];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[1] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "1st_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
				
				case 1:
					/* LC2（２回目レーンチェンジ）制御設定 */
					k = LC[2];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[2] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "2nd_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
				
				case 2:
					/* LC3（３回目レーンチェンジ）制御設定 */
					k = LC[3];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[3] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "3rd_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
				
				case 3:
					/* LC4（４回目レーンチェンジ）制御設定 */
					k = LC[4];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[4] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "4th_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
				
				case 4:
					/* LC5（５回目レーンチェンジ）制御設定 */
					k = LC[5];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[5] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "5th_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
					
				case 5:
					/* LC6（６回目レーンチェンジ）制御設定 */
					k = LC[6];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[6] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "6th_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
					
				case 6:
					/* LC7（７回目レーンチェンジ）制御設定 */
					k = LC[7];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[7] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "7th_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
				
				case 7:
					/* LC8（８回目レーンチェンジ）制御設定 */
					k = LC[8];
        			if( getSwFlag(SW_1) ) {
            			k ++;
            			if( k > 200 ) k = 200;
        			}
        			if( getSwFlag(SW_0) ) {
            			k --;
            			if( k < 0 ) k = 0;
        			}
        			LC[8] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
	        		lcdPrintf( "8th_LC = %2d     ", k );
					lcdPosition( 0, 1 );
				 	lcdPrintf( "0:Sin 1:Con 2:NP" );
					break;
					
				}							// lcd_pattern
					
				break;						// lcd_bank case 3 break
		
			case 4:							// lcd_bank case 4
				// カーブモータ出力設定　
    			if( cnt1 >= 300 && getSwFlag(SW_4) ) {
					lcd_bank++;
					lcd_pattern = 0;
        			setBeepPatternS( 0xa000 );
					cnt1 = 0;
					break;
				}
    			if( getSwFlag(SW_3) ) {
        			lcd_pattern++;
        			if( lcd_pattern == 8 ){ 
						lcd_bank++;
						lcd_pattern = 0;
						setBeepPatternS( 0xa800 );
					}
    			}
    			if( getSwFlag(SW_2) ) {
        			lcd_pattern--;
        			if( lcd_pattern == -1 ) lcd_pattern = 7;
    			}
				
    			switch( lcd_pattern ) {
		
				case 0:
        			/* R600走行フロントアウト出力値設定 */
					k = data_buff[DF_R600_Fo];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_R600_Fo] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "R600_Fo_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R600_Fo] % 2 );
					break;
			
				case 1:
        			/* R600走行フロントイン出力値設定 */
					k = data_buff[DF_R600_Fi];
        			if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_R600_Fi] = k;

	        		/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "R600_Fi_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R600_Fi] % 2 );
					break;
		
				case 2:
        			/* R600走行リアアウト出力値設定 */
					k = data_buff[DF_R600_Ro];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 250 ) k = 250;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_R600_Ro] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "R600_Ro_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R600_Ro] % 2 );
					break;	
			
				case 3:
        			/* R600走行リアアイン出力値設定 */
					k = data_buff[DF_R600_Ri];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 250 ) k = 250;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_R600_Ri] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "R600_Ri_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R600_Ri] % 2 );
					break;
				
				case 4:
        			/* R450走行フロントアウト出力値設定 */
					k = data_buff[DF_R450_Fo];
        			if( getSwFlag(SW_1) ) {
            			k++;
            			if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
        			}
        			data_buff[DF_R450_Fo] = k;

        			/* LCD処理 */
        			lcdPosition( 0, 0 );
        			lcdPrintf( "R450_Fo_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R450_Fo] % 2 );
					break;
			
				case 5:
        			/* R450走行フロントイン出力値設定 */
					k = data_buff[DF_R450_Fi];
        			if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 250 ) k = 250;
        			}
        			if( getSwFlag(SW_0) ) {
            			k--;
            			if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_R450_Fi] = k;

	        		/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "R450_Fi_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R450_Fi] % 2 );
					break;
		
				case 6:
        			/* R450走行リアアウト出力値設定 */
					k = data_buff[DF_R450_Ro];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 250 ) k = 250;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_R450_Ro] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "R450_Ro_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R450_Ro] % 2 );
					break;	
			
				case 7:
        			/* R450走行リアアイン出力値設定 */
					k = data_buff[DF_R450_Ri];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 250 ) k = 250;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_R450_Ri] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "R450_Ri_Pw = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "Motor Mode = %d  ", data_buff[DF_R450_Ri] % 2 );
					break;
				}							// lcd_pattern
				
				break;						// lcd_bank case 4 break
		
			case 5:							// lcd_bank case 5
				// 目標速度設定　
    			if( cnt1 >= 300 && getSwFlag(SW_4) ) {
					lcd_bank++;
					lcd_pattern = 0;
        			setBeepPatternS( 0xa000 );
					cnt1 = 0;
					break;
				}
    			if( getSwFlag(SW_3) ) {
        			lcd_pattern++;
        			if( lcd_pattern == 15 ){
						lcd_bank++;
						lcd_pattern = 0;
						setBeepPatternS( 0xa800 );
					}
    			}
    			if( getSwFlag(SW_2) ) {
        			lcd_pattern--;
        			if( lcd_pattern == -1 ) lcd_pattern = 14;
    			}
				
    			switch( lcd_pattern ) {
		
				case 0:
        			/* 直線走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_s];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_s] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_s = %3d   ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "ADL%4d  ADR%4d",AD_L1>>2,AD_R1>>2 );
					break;
		
				case 1:
        			/* 曲線走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_c];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_c] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_c = %3d   ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
		
				case 2:
        			/* レーンチェンジ走行エンコーダカウント設定（単独レーンチェンジ） */
					k = data_buff[DF_CNT_RC_S];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_RC_S] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_RC_Sng= %2d", k );
					lcdPosition( 0, 1 );
	        		lcdPrintf( " %4d %4d %4d ", (signed char)data_buff[DF_RCS_ANG1],
					(signed char)data_buff[DF_RCS_ANG2],(signed char)data_buff[DF_RCS_ANG3] );
					break;
				
				case 3:
        			/* レーンチェンジ走行エンコーダカウント設定（連続レーンチェンジ） */
					k = data_buff[DF_CNT_RC_C];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_RC_C] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_RC_Cnt= %2d", k );
					lcdPosition( 0, 1 );
	        		lcdPrintf( " %4d %4d      ", (signed char)data_buff[DF_RCC_ANG1],
					(signed char)data_buff[DF_RCC_ANG2] );
					break;
		
				case 4:
        			/* レーンチェンジ走行エンコーダカウント設定（ポールなしレーンチェンジ） */
					k = data_buff[DF_CNT_RC_NP];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_RC_NP] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_RC_NP = %2d", k );
					lcdPosition( 0, 1 );
	        		lcdPrintf( " %4d %4d %4d ", (signed char)data_buff[DF_RCNP_ANG1],
					(signed char)data_buff[DF_RCNP_ANG2],(signed char)data_buff[DF_RCNP_ANG3] );
					break;
		
				case 5:
        			/* クランク走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_CL];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_CL] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_CL = %3d  ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
		
				case 6:
        			/* 低速進入カーブブレーキ設定 */
					k = data_buff[DF_B_LCurve];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < -100 ) k = -100;
	        		}
	        		data_buff[DF_B_LCurve] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "B_LspCurve = %3d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
					
				case 7:
        			/* 蛸壺ブレーキ設定 */
					k = data_buff[DF_B_Tako];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < -100 ) k = -100;
	        		}
	        		data_buff[DF_B_Tako] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "B_Tako = %3d    ", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
	
				case 8:
        			/* 上り坂走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_SL_UP];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_SL_UP] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_SL_UP = %2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
	
				case 9:
        			/* 坂頂上走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_SL_TOP];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_SL_TOP] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_SL_TOP =%2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;

				case 10:
        			/* 坂頂上直線走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_SL_ST];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_SL_ST] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_SL_ST = %2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
	
				case 11:
        			/* 下り坂走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_SL_DN];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_SL_DN] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_SL_DN = %2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
					
				case 12:
        			/* 坂道下走行エンコーダカウント設定 */
					k = data_buff[DF_CNT_SL_BOT];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_CNT_SL_BOT] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_SL_Bt = %2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 13:
        			/* 坂道下平坦走行エンコーダカウント設定 */
					k = data_buff[DF_data];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 100 ) k = 100;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_data] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "Speed_SL_End= %2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "BAR ANGLE = %4d", getServoAngle() );
					break;
				
				case 14:
        			/* 坂道下ブレーキ設定 */
					k = data_buff[DF_SL_BT_Brake];
	        		if( getSwFlag(SW_1) ) {
	            		k++;
	            		if( k > 2 ) k = 2;
	        		}
	        		if( getSwFlag(SW_0) ) {
	            		k--;
	            		if( k < 0 ) k = 0;
	        		}
	        		data_buff[DF_SL_BT_Brake] = k;

        			/* LCD処理 */
	        		lcdPosition( 0, 0 );
	        		lcdPrintf( "SL_BT_Brake = %2d", k );
					lcdPosition( 0, 1 );
					lcdPrintf( "0:No   1:S   2:D" );
					break;
				}							// lcd_pattern
				
				break;						// lcd_bank case 5 break
			
			case 6:							// lcd_bank case 5
				// 設定値保存、スタート準備　
    			if( cnt1 >= 300 && getSwFlag(SW_4) ) {
					lcd_bank = 1;
					lcd_pattern = 0;
        			setBeepPatternS( 0xa000 );
					cnt1 = 0;
					break;
				}
    			if( getSwFlag(SW_1) ) {
					cnt1 = 0;
					lcdPosition( 0, 0 );
					lcdPrintf( "                " );
					lcdPosition( 0, 1 );
					lcdPrintf( "                " );
					while( cnt1 <= 500 );
					
					while( !( getSwFlag(SW_3) ) ){
						k = data_buff[DF_start_dl_time];
	        			if( getSwFlag(SW_1) ) {
	            			k++;
	            			if( k > 99 ) k = 99;
	        			}
	        			if( getSwFlag(SW_0) ) {
	            			k--;
	            			if( k < 0 ) k = 0;
	        			}
	        			data_buff[DF_start_dl_time] = k;

						lcdPosition( 0, 0 );
	        			lcdPrintf( "start dly %02d sec", k );
						lcdPosition( 0, 1 );
						lcdPrintf( "SW3: set & start" );
					}
					
					setBeepPatternS( 0x8000 );
					lcdPosition( 0, 0 );
	        		lcdPrintf( "Start setting..." );
					lcdPosition( 0, 1 );
					lcdPrintf( "                " );
            		clearI2CEeprom( &p2, 7 );
            		setBeepPatternS( 0xcc00 );
					blockEraseDataFlash( 0x3400 );
					writeDataFlash( 0x3400, data_buff, DF_SIZE );
					
					if( !(data_buff[DF_R600_Fo] % 2) ){
							r6m_mode_fo = B;
					}else{
							r6m_mode_fo = F;
					}
					if( !(data_buff[DF_R600_Fi] % 2) ){
							r6m_mode_fi = B;
					}else{
							r6m_mode_fi = F;
					}
					if( !(data_buff[DF_R600_Ro] % 2) ){
							r6m_mode_ro = B;
					}else{
							r6m_mode_ro = F;
					}
					if( !(data_buff[DF_R600_Ri] % 2) ){
							r6m_mode_ri = B;
					}else{
							r6m_mode_ri = F;
					}
					if( !(data_buff[DF_R450_Fo] % 2) ){
							r4m_mode_fo = B;
					}else{
							r4m_mode_fo = F;
					}
					if( !(data_buff[DF_R450_Fi] % 2) ){
							r4m_mode_fi = B;
					}else{
							r4m_mode_fi = F;
					}
					if( !(data_buff[DF_R450_Ro] % 2) ){
							r4m_mode_ro = B;
					}else{
							r4m_mode_ro = F;
					}
					if( !(data_buff[DF_R450_Ri] % 2) ){
							r4m_mode_ri = B;
					}else{
							r4m_mode_ri = F;
					}
					
					lcdPosition( 0, 0 );
	        		lcdPrintf( "Remove LCD Panel" );
					lcdPosition( 0, 1 );
					lcdPrintf( "Push Start SW..." );
					
					iSensorPattern = 0;
            		pattern = 1;
            		cnt1 = 0;
            		break;
    			}
				if( getSwFlag(SW_0) ) {
        			setBeepPatternS( 0xf050 );
					lcdPosition( 0, 1 );
					lcdPrintf( "                " );
					cnt1 = 0;
					blockEraseDataFlash( 0x3400 );
					writeDataFlash( 0x3400, data_buff, DF_SIZE );
					while( cnt1 <= 500 );
        			break;
    			}
				lcdPosition( 0, 0 );
	        	lcdPrintf( "SW1:start       " );
				lcdPosition( 0, 1 );
				lcdPrintf( "SW0:data_save   " );
				break;						// lcd_bank case 5 break
			}
        break;

	case 1:
		/* LCD基板取り外し待ち */
		if( cnt1 <= 100 ){
			p4_5 = 1;
		}else if( cnt1 <= 1000 ){
			p4_5 = 0;
		}else{
			cnt1 = 0;
		}
		
		if( pushsw_get() ) {
			p4_5 = 1;
			cnt1 = 0;
			pattern = 2;
		}
		break;
	
	case 2:
		/* プッシュスイッチチャタリング待ち */		
		if( cnt1 >= 500 ){
			cnt1 = 0;
			pattern = 3;
		}
		break;

    case 3:
        /* スタートバー開待ち */
		if( cnt1 <= 250 ){
			p4_5 = 1;
		}else if( cnt1 <= 500 ){
			p4_5 = 0;
		}else{
			cnt1 = 0;
		}
		
        servoPwmOut( iServoPwm / 2 );
		
        if( !startbar_get() ) {
            iAngle0 = getServoAngle();
			AD_SL0 = AD_SL_P;
			k = data_buff[DF_DGsupL];
			DGsup_L = k;
			k = data_buff[DF_DGsupH];
			DGsup_H = k;
			lEncoderLine = lEncoderTotal = 0;
			EncStop = (long)data_buff[DF_EncTotal] * 1000;
            cnt1 = 0;
			cnt_sl_up = 0;
			cnt_sl_dn = 0;
			st_mode = 1;
			k = data_buff[DF_data] ;
            pattern = 4/*10*/;
			//saveIndex = 0;
            //saveFlag = 1;
            break;
        }
		
		if( pushsw_get() ) {			/* プッシュスイッチによるスタート */
        	iAngle0 = getServoAngle();  /* 0度の位置記憶                */
			AD_SL0 = AD_SL_P;			/* センサバーピッチ角初期値記憶	*/
			k = data_buff[DF_DGsupL];
			DGsup_L = k;
			k = data_buff[DF_DGsupH];
			DGsup_H = k;
			lEncoderLine = lEncoderTotal = 0;
			EncStop = (long)data_buff[DF_EncTotal] * 1000;
            cnt1 = 0;
			cnt_sl_up = 0;
			cnt_sl_dn = 0;
			st_mode = 1;
			k = data_buff[DF_data] ;
            pattern = 4/*10*/;
			setBeepPatternS( 0x8000 );
			//saveIndex = 0;
            //saveFlag = 1;               /* データ保存開始               */
            break;
		}
		break;
	
	case 4:
		servoPwmOut( iServoPwm / 2 );
		
		if( cnt1 >= data_buff[DF_start_dl_time] * 1000 ){
			pattern = 10;
			cnt1 = 150;
			lcd_bank = 0;
			saveIndex = 0;
           	saveFlag = 1;               /* データ保存開始               */
			break;
		}				 
		break;
	
	case 10:///////////////////////////////////////////////////////////////////////////
        	/* スタートトレース *//////////////////////////////////////////////////////
			///////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		if( cnt1 >= 500 ){
			run_start = 1;
			c_out = 1;
			break;
		}
		
		if( lEncoderTotal-lEncoderLine >= 300 ) {
			run_start = 1;
			iAngle0 = iAngle0_buff = AD_b_avg;
			AD_SL0 = AD_SL_P;
			cnt1 = 200;
			cnt_run = 0;
			//s_in = iEncoder;
            pattern = 11;
			break;
        }
  
  		AD_SL0 = AD_SL_P;					/* センサバーピッチ角初期値記憶	*/	
  
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
			
		motor2_f( 100 ,100 );
		motor2_r( 100, 100 );
		
		break;
		
			
    case 11:///////////////////////////////////////////////////////////////////////////
        	/* 通常トレース *//////////////////////////////////////////////////////////
			///////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;

		if( sl_up ){
			
			switch( cnt_sl_st ){
				
				case 1:
					if( i <= -15 || i >= 15 ){
						cnt_sl_st = 2;
						lEncoderLine = lEncoderTotal;
						Down_SP = iEncoder;
						pattern = 112;
					}
					break;
				
				case 2:
				default:
					lEncoderLine = lEncoderTotal;
					Down_SP = iEncoder;					
					pattern = 112;
					break;
				
			}
		}
		
		if( iEncoder >= 62  ){
			R = 600;
		}else{
			R = 450;
		}
		
		/***** iAngle値の検出によるカーブ進入判断 *****/
			
		if( iAngle >= 5 ){
			
			if( i < -30 ){
				
					if( iEncoder >= 55/*53*//*46*/  ){
						st_mode = 0;
						cnt_st = 0;
						r_tako = 0;
						lEncoderLine = lEncoderTotal;
						pattern = 122;
            			break;
					
					}else{
						st_mode = 0;
						cnt_st = 0;
						r_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 128;
						break;
					
					}
			
			}else if( i < -8 ){
				
				if( st_mode ){
					
					if( iEncoder >= 50/*46*/ ){
						st_mode = 0;
						cnt_st = 0;
						r_tako = 0;
						lEncoderLine = lEncoderTotal;
						pattern = 122;
            			break;
			
					}else{
						st_mode = 0;
						cnt_st = 0;
						r_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 128;
						break;				
					}
					
				}/*else{
					if( iEncoder >= 50 ){
						st_mode = 0;
						cnt_st = 0;
						r_tako = 0;
						lEncoderLine = lEncoderTotal;
						pattern = 122;
            			break;
			
					}else{
						st_mode = 0;
						cnt_st = 0;
						r_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 128;
						break;				
					}
				}*/
			
			}else if( i > 30 ){
					
					if( iEncoder >= 55/*53*//*46*/ ){
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						lEncoderLine = lEncoderTotal;
						pattern = 132;
            			break;
					
					}else{
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 138;
						break;
					
					}
					
			}else if( i > 8 ){
				
				if( st_mode ){
					
					if( iEncoder >= 50/*46*/ ){
						lEncoderLine = lEncoderTotal;
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						pattern = 132;
            			break;
			
					}else{
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 138;
						break;				
					}
				}/*else{
					if( iEncoder >= 50 ){
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						lEncoderLine = lEncoderTotal;
						pattern = 132;
            			break;
			
					}else{
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 138;
						break;				
					}
				}*/
			}
					
		}else{
			
			if( i <= -30 ){
				
				if( iEncoder >= 41 ){
					st_mode = 0;
					cnt_st = 0;
					r_tako = 0;
					iAngle_max = 0;
					CinPower_max = 0;
					cnt_CCont = 0;
					pattern = 128;
					break;
					
				}else{
					
					st_mode = 0;
					cnt1 = 0;
					cnt_st = 0;
					r_tako = 0;
					iAngle_max = 0;
					CinPower_max = 0;
					pattern = 12;
					break;
				}
				
			}
			
			if( i >= 30 ){
				
					if( iEncoder >= 41 ){
						st_mode = 0;
						cnt_st = 0;
						l_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						cnt_CCont = 0;
						pattern = 138;
						break;
						
					}else{
						st_mode = 0;
						cnt1 = 0;
						cnt_st = 0;
						l_tako = 0;
						iAngle_max = 0;
						CinPower_max = 0;
						pattern = 15;
						break;
					}
			}
		}
						
						
		/**************** 直線走行処理 ****************/
/*		
		if( st_mode && cnt1 >= 50 && iEncoder >= 50 ){
			
			if( ( AD_L1 >> 2 ) <= data_buff[DF_Cin_Sens] ){
					
				cnt_dgL_check ++;
					
				if( cnt_dgL_check >= 2 ) {
					pattern = 115;
					break;
				}
				
			}else{
				cnt_dgL_check = 0;
			}
				
			if( ( AD_R1 >> 2 ) <= data_buff[DF_Cin_Sens] ){
					
				cnt_dgR_check ++;
					
				if( cnt_dgR_check >= 2 ) {
					pattern = 116;
					break;
				}
				
			}else{
				cnt_dgR_check = 0; 
			}
		}
*/		
		servoPwmOut( iServoPwm );
		
		Basic_run_power( i );
			
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}
  
        break;
	
	case 12:///////////////////////////////////////////////////////////////////////////////
			/* 左カーブ走行処理 *//////////////////////////////////////////////////////////
			///////////////////////////////////////////////////////////////////////////////
		
		//check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 2;
		
		if( i >= -50 && iAngle < 0 ){
			check_line  = 1;
		}else{
			check_line  = 0;
		}
												
		if( iAngle >= 5 ){
			
			if ( cnt1 <= 70 ){
				st_mode = 0;
				cnt_st = 0;
				iAngle_max = 0;
				CinPower_max = 0;
				cnt_CCont = 0;
				pattern = 128;
				break;
				
			}else if( iEncoder >= 40 ){
				pattern = 129;
				break;
			}
		}


		if( R1_get() && !sl_up ){
			
			cnt_sens++;
			
			if( cnt_sens >= 2 ){
				DG_sup = 0;
				pattern = 14;
				break;
			}
		}else{
			cnt_sens = 0;
		}
		
		if( i <= -40 && sl_up ){
			cnt_sl_st = 2;
		}
		
		if( sl_up &&  i > -20 && cnt_sl_st >= 2 ){
			SL_Curve = 1;
			lEncoderLine = lEncoderTotal;
			Down_SP = iEncoder;
			pattern = 112;
			break;
		}
		
		if( i > -25 && iAngle <= -2 ) {
			
			if( cnt1 <= 30 ){
				//s_in = iEncoder;
				l_tako = 2;
				tako2_Angle = i;
				pattern = 11;
				break;
				
			}else if( cnt1 <= 50 ){
				l_tako = 2;
				cnt1 = 0;
				pattern = 11/*13*/;
				break;
					
			}else{
				l_tako = 0;
				cnt1 = 0;
				pattern = 11/*13*/;
				break;
			}
		}
		
		if( cnt1 >= 10 && i >= -5 ){
			//s_in = iEncoder;
			pattern = 11;
			
			if( cnt1 <= 50 ){
					l_tako = 2;
					tako2_Angle = i;
					
			}else{
					l_tako = 0;
			}
			break;
		}
		
		if( i > 0 ){
			cnt1 = 0;
			l_tako = 0;
			cnt_cc = 0;
			pattern = 15;
			break;
		}
		
		if( sl_up && !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 5;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm );
		
		}
		
		if( cnt_cc <= 5 ){
			PowerSet = 0;
		}
			
		if( PowerSet == 0 ){
				
			R600_Fo = data_buff[DF_R600_Fo];
			R600_Fi = data_buff[DF_R600_Fi];
			R600_Ro = data_buff[DF_R600_Ro];
			R600_Ri = data_buff[DF_R600_Ri];
			R450_Fo = data_buff[DF_R450_Fo];
			R450_Fi = data_buff[DF_R450_Fi];
			R450_Ro = data_buff[DF_R450_Ro];
			R450_Ri = data_buff[DF_R450_Ri];
								
			PowerSet = 1;
		}	
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}
		
		break;
		
	case 14:////////////////////////////////////////////////////////////////////////////////
			/* Sカーブ左→右走行処理 *//////////////////////////////////////////////////////
			////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		DG_sup = 1;
		
		if( iEncoder >= 53 ){
			pattern = 137;
			break;
		}
				
		if(( ( sensor_inp(MASK00110) == 0x04 ) && ( ( AD_R1>>2 ) >= 225 ) ) || st ) {
			
			cnt_sens++;
			
			if( cnt_sens >= 2 ){
				cnt_sens = 0;
				cnt1 = 0;
				//hs_in = 0;
				//st_mode = 0;
				//s_in = iEncoder;
				DG_sup = 1;
				pattern = 11;
				break;
			}
		}else{
			cnt_sens = 0;
		}
		
		//servoPwmOut( iServoPwm );
		if( iAngle >= -10 ){ 
			servoPwmOut( -90 );
		}else if( iAngle >= -30 ){ 
			servoPwmOut( -70 );
		}else{
			servoPwmOut( -30 );
		}
		
		if( i < 0 ){
				
			if( iAngle >= -5 ){
					
				motor_mode_f( F, B );
    			motor_mode_r( F, B );
				
				motor2_f( 20 ,   0 );	
				motor2_r(  0 , -10 );
				
			}else{
					
				motor_mode_f( F, F );
    			motor_mode_r( F, B );
				
				motor2_f( 50, diff_fi(0) );									
				motor2_r( 0 ,0 );
				
			}
			
		}else{
				motor_mode_f( F, F );
    			motor_mode_r( F, B );
				
				motor2_f( 0, diff_fi(0) );									
				motor2_r( 100 ,diff_ri(30) );
		}
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}
		
		break;
	
	case 15:////////////////////////////////////////////////////////////////////////////////
			/* 右カーブ走行処理 *///////////////////////////////////////////////////////////
			////////////////////////////////////////////////////////////////////////////////
		
		//check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 2;
		
		if( i <= 50 && iAngle < 0 ){	
			check_line  = 1;
		}else{
			check_line  = 0;
		}
		
												
		if( iAngle >= 5 ){
			
			if( cnt1 <= 70 ){
				st_mode = 0;
				cnt_st = 0;
				iAngle_max = 0;
				CinPower_max = 0;
				cnt_CCont = 0;
				pattern = 138;
				break;
		
			}else if( iEncoder >= 40 ){
				pattern = 139;
				break;
			}
		}

		if( (L1_get() && !sl_up) || (AD_L1 < 200 && !sl_up)){	/*20241220追加*/
			
			cnt_sens++;
			
			if( cnt_sens >= 2 ){
				cnt_sens = 0;
				DG_sup = 0;
				pattern = 17;
				break;
			}
		}else{
			cnt_sens = 0;
		}
		
		if( i >= 40 && sl_up ){
			cnt_sl_st = 2;
		}
		
		if( sl_up &&  i < 20 && cnt_sl_st >= 2 ){
			SL_Curve = 2;
			lEncoderLine = lEncoderTotal;
			Down_SP = iEncoder;
			pattern = 112;
			break;
		}
		
		if( i < 25 && iAngle <= -2 ) {
			
			if( cnt1 <= 30 ){
				//s_in = iEncoder;
				r_tako = 2;
				tako2_Angle = i;
				pattern = 11;
				break;
				
			}else if( cnt1 <= 50 ){
				r_tako = 2;
				cnt1 = 0;
				pattern = 11/*16*/;
				break;
					
			}else{
				r_tako = 0;
				cnt1 = 0;
				pattern = 11/*16*/;
				break;
			}
		}
		
		if( cnt1 >= 10 && i <= 5 ){
			//s_in = iEncoder;
			pattern = 11;
			
			if( cnt1 <= 50 ){
					r_tako = 2;
					tako2_Angle = i;
					
			}else{
					r_tako = 0;
			}
			break;
		}
		
		if( sl_up && !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 5;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm );
		
		}
		
		if( cnt_cc <= 5 ){
			PowerSet = 0;
		}
					
		if( PowerSet == 0 ){
				
			R600_Fo = data_buff[DF_R600_Fo];
			R600_Fi = data_buff[DF_R600_Fi];
			R600_Ro = data_buff[DF_R600_Ro];
			R600_Ri = data_buff[DF_R600_Ri];
			R450_Fo = data_buff[DF_R450_Fo];
			R450_Fi = data_buff[DF_R450_Fi];
			R450_Ro = data_buff[DF_R450_Ro];
			R450_Ri = data_buff[DF_R450_Ri];
								
			PowerSet = 1;
		}
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}
		
		break;
		
	case 17:///////////////////////////////////////////////////////////////////////////////
			/* Sカーブ右→左走行処理 */////////////////////////////////////////////////////
			///////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		DG_sup = 1;
		
		if( iEncoder >= 53 ){
			pattern = 127;
			break;
		}
				
		if(( ( sensor_inp(MASK01100) == 0x04 ) && ( ( AD_L1>>2 ) >= 225 ) ) || st ) {
			
			cnt_sens++;
			
			if( cnt_sens >= 2 ){
				cnt_sens = 0;	
				cnt1 = 0;
				//hs_in = 0;
				//st_mode = 0;
				//s_in = iEncoder;
				DG_sup = 1;
				pattern = 11;
				break;
			}
		}else{
			cnt_sens = 0;
		}
		
		//servoPwmOut( iServoPwm );
		if( iAngle >= -10 ){
			servoPwmOut( 90 );
		}else if( iAngle >= -30 ){ 
			servoPwmOut( 70 );
		}else{
			servoPwmOut( 30 );
		}
		
		if( i > 0 ){
			if( iAngle >= -5 ){
				
				motor_mode_f( B, F );
    			motor_mode_r( B, F );
				
				motor2_f(   0 , 20 );
				motor2_r( -10 ,  0 );
			
			}else{
				
				motor_mode_f( F, F );
    			motor_mode_r( B, F );
				
				motor2_f( diff_fi(0), 50 );									
				motor2_r( 0 ,0 );
			
			}
				
			
		}else{
				motor_mode_f( F, F );
	    		motor_mode_r( B, F );
				
				motor2_f( diff_fi(0), 0 );									
				motor2_r( diff_ri(30) ,100 );
		}
		
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}
		
		break;
	
	case 21:////////////////////////////////////////////////////////////////////////////
        /* １本目のクロスライン進入時間記憶 *///////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////

		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		r_tako = 0;
		l_tako = 0;
		
		sl_up = 0;
		
		//DG_sup = 0;
		lEncoderLine = lEncoderTotal;
		cnt1 = 0;
		pattern = 24/*22*/;
			
        break;
		
	case 24://////////////////////////////////////////////////////////////////////////
        /* クランク旋回直前までの走行 *///////////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		if( slope_get == 1 ){
			
			BarPitch_Max = 0;
			pattern_buff2 = pattern;
			pattern = 101;
            break;
		}
		
		/*if( i > 100 ) {
			//s_in = iEncoder;
            pattern = pattern_buff;
			cnt1 = 0;
			DG_sup = 1;
			break;
        } 
  
  		if( i < -100 ) {
			//s_in = iEncoder;
            pattern = pattern_buff;
			cnt1 = 0;
			DG_sup = 1;
			break;
		}*/
		
		if( lEncoderTotal-lEncoderLine >= 400 ) {
			
			DG_sup = 0;
			lEncoderLine = lEncoderTotal;
            pattern = 25;
			break;
        }
		
  		servoPwmOut( iServoPwm );
  		CL_in_speed();
		
		break;
	
	case 25://////////////////////////////////////////////////////////////////////////
        /* クロスライン後のトレース、クランク旋回方向検出 *///////////////////////////
		//////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		switch( sensor_inp(MASK10001) ){
			
			//case 0x1c:
			//case 0x1e:
			case 0x10:
				CL_sens ++;
				
				if( CL_sens >= 3 ){
					pattern = 31;
	        		break;
				}
				break;
	 
        	//case 0x07:
			//case 0x0f:
			case 0x01:
            /* 右クランクと判断→右クランククリア処理へ */
				CR_sens ++;
				
				if( CR_sens >= 3 ){
					pattern = 41;
	        		break;
				}
				break;
				
			default:
				CL_sens = 0;
				CR_sens = 0;
				break;
				
		}
		
		/*if( i > 70 ) {
			//s_in = iEncoder;
            pattern = pattern_buff;
			cnt1 = 0;
			DG_sup = 1;
			break;
        } 
  
  		if( i < -70 ) {
			//s_in = iEncoder;
            pattern = pattern_buff;
			cnt1 = 0;
			DG_sup = 1;
			break;
		}*/
		
		if( lEncoderTotal-lEncoderLine >= 1150 ) {
			lEncoderLine = lEncoderTotal;
			DG_sup = 1;
            pattern = pattern_buff;
			break;
        }
  
  		if( i <= -10 || i >= 10 || !C_get  ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			//servoPwmOut( iServoPwm / 2 );
			servoPwmOut( iServoPwm / 3 * 2 );
		
		}
		
  		//servoPwmOut( iServoPwm );
  		CL_in_speed();
		
		break;		

	case 31://////////////////////////////////////////////////////////////////////////////
        /* 左クランククリア処理（設定角度まで切る） */////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
			
		if( i < -110 ) {
			iAngle_In = iAngle;
			cnt1 = 0;
			pattern = 32;
			break;
		}
		
		if(  sensor_inp(MASK00111) ){
			CL_out = 1;
		}
		
		switch( sensor_inp(MASK11111) ){
			case 0:
				CL_out = 0;
				break;
			default:
				break;
		}
		
		servoPwmOut( 100 );
		 
		motor_mode_f( B, F );
    	motor_mode_r( B, B );
		
		if( iAngle <= 8 ){
			
			motor2_f( -100 ,   0 );	
			motor2_r(  -50 ,   0 );
			
		}else if( iAngle <= 20 ){
		
			motor2_f( -100 ,  15 );	
			motor2_r(  -50 ,   0 );
			
		}else{
			
			motor2_f( -50 , 15 );	
			motor2_r( -50 ,  0 );
		
		}
		 
        break;

	case 32:///////////////////////////////////////////////////////////////////////////////
		/*	逆ハンドルブレーキ	*/////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		  
  		if(  sensor_inp(MASK00111) ){
			CL_out = 1;
		}
		
		switch( sensor_inp(MASK11111) ){
			case 0:
				CL_out = 0;
				break;
			default:
				break;
		}
		
		if( ( iAngle <= ( iAngle_In - 1 ) ) || ( cnt1 >= 30 ) ){
			iSetAngle = -130;	//-135;
			pattern = 33;
            break;
		}
  	 
	 	servoPwmOut( -70 );
		
		motor_mode_f( F, F );
    	motor_mode_r( B, B );
		
		motor2_f( diff_fi( 30 ) , 40 );	
		motor2_r( -40           , diff_ro( 0 ) );
		
        break;
	
	case 33:///////////////////////////////////////////////////////////////////////////////
		/*	ハンドルキープ　左センサ反応待ち	*//////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		  
  		if(  sensor_inp(MASK00111) ){
			CL_out = 1;
		}
		
		switch( sensor_inp(MASK11111) ){
			case 0:
				CL_out = 0;
				break;
			default:
				break;
		}
		
		if( ( sensor_inp(MASK11000) ) && CL_out == 0 ){
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				pattern = 34;
            	break;
			}
					
        }else{
			cnt_dgsens = 0;
		}
  	 
	 	servoPwmOut( iServoPwm2 );
		
		if( CL_out ) {
			
			motor_mode_f( F, F );
    		motor_mode_r( B, B );
			
			motor2_f( diff_fi( 30 ) , 40 );	
			motor2_r( -40/*-30*/ 	, diff_ro( 0 ) );
			
		}else{
			
			motor_mode_f( F, F );
    		motor_mode_r( B, F );
			
			motor2_f( diff_fi( 30 ) , 40  );	
			motor2_r( diff_ri( 0 )  , diff_ro( 0 ) );
		}
		
        break;
		
	case 34://///////////////////////////////////////////////////////////////////////////
        /* ハンドルキープ　中央センサ反応待ち *//////////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////
		
		//b = sensor_inp(MASK01110);
		//if( b == 0x04 || b == 0x06 ) {
		if( iAD_RL <= -5 && C_get() ) {
				 cnt_dgsens++;
			
				if( cnt_dgsens >= 3 ){
					cnt_dgsens = 0;
					lEncoderLine = lEncoderTotal;
					iSensorPattern = 0;
					DG_sup = 1;
					cnt1 = 0;
            		pattern = 35;
            		break;
				}
					
        }else{
			cnt_dgsens = 0;
		}
  
  		//servoPwmOut( iServoPwm2 );
		
		if( iAD_L < 0 ){
			iSetPwm = iAD_L; // / 2;// * 2;						//20211007
		
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm2 / 4 );
		}
		
		motor_mode_f( F, B );
    	motor_mode_r( F, F );
		
		motor2_f( 100 ,80 );
		motor2_r( diff_ri( 50 ) ,diff_ro( 80 ) );
  	 
        break;
	
	case 35://///////////////////////////////////////////////////////////////////////////
        /* 左クランククリア処理（サーボ切り返し） *//////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////
		
		//if( cnt1 >= 31 || iServoPwm >= 20 || iAngle <= -5 ){
		if( iAD_RL > 0 /*|| R1_get()*/ || ( lEncoderTotal-lEncoderLine >= 100 ) ) {
			
			cnt_sens ++;
			
			if( cnt_sens >= 3 ){
				cnt_sens = 0;
				lEncoderLine = lEncoderTotal;
				pattern = 37;
	            break;
			}
		}else{
			cnt_sens = 0;
		}
		
		//servoPwmOut( -100 );
		
		iSetPwm = iAD_RL * 6;
		
		if( iSetPwm <= -100 ){
			iSetPwm =  -100;
		}
		if( iSetPwm >= 100 ){
			iSetPwm =  100;
		}
		
		if( R2_get() ){
			servoPwmOut( -80 );
		}else{
			servoPwmOut( iSetPwm );
		}
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		motor2_f( 100 ,100 );
		motor2_r( diff_ri( 50 ) ,diff_ro( 80 ) );
		
        break;
	
	case 36://///////////////////////////////////////////////////////////////////////////////
		/* 少し時間が経つまで待つ（坂道センサ反応防止） *////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 0;
		Trace_Gain  = 1;
		
		clank_out = 1;
		
		if( cnt1  >= 50 ) {
            pattern = 37;
			break;
        }
  	
		if( R2_get() ){
			servoPwmOut( -70 );
		}else{
			servoPwmOut( iServoPwm );
		}
		
		motor_mode_f( F, B );
    	motor_mode_r( F, F );
			
		motor2_f( 100 ,30 );	
		motor2_r( diff_ri( 100 ) ,diff_ro( 100 ) );	
		
        break;
		
	
	case 37://///////////////////////////////////////////////////////////////////////////////
		/* 少し時間が経つまで待つ *//////////////////////////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( sensor_inp(MASK00010) ) {
			if( !clank_out ){
				cnt1 = 0;
			}
			pattern = 36;
			break;
		}
		
		if( lEncoderTotal-lEncoderLine >= 250 ) {
			cnt1 = 0;
			CL_out = 0;
			clank_out = 0;
			st_mode = 0;
			cnt_st = 0;
            pattern = 11;
			break;
        }
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
			
		motor2_f( 100/*diff_fi( 150 )*/ ,100 );	
		//motor2_r( diff_ri( 100 ) ,diff_ro( 100 ) );
		motor2_r( 100 ,100 );
		
        break;	
		
	case 41://////////////////////////////////////////////////////////////////////////////
        /* 右クランククリア処理（設定角度まで切る） */////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
	
		if( i > 110 ) {	
			iAngle_In = iAngle;
			cnt1 = 0;
			pattern = 42;
			break;
		}
		
		if(  sensor_inp(MASK11100) ){
			CL_out = 1;
		}
		
		switch( sensor_inp(MASK11111) ){
			case 0:
				CL_out = 0;
				break;
			default:
				break;
		}
		
		servoPwmOut( -100 );
		 
		motor_mode_f( F, B );
    	motor_mode_r( B, B );
		
		if( iAngle <= 8 ){
			
			motor2_f(    0 ,-100 );	
			motor2_r(    0 , -50 );
		
		}else if( iAngle <= 20 ){
		
			motor2_f(   15 ,-100 );	
			motor2_r(    0 , -50 );
		
		}else{
			
			motor2_f(   15 ,-50 );	
			motor2_r(    0 ,-50 );
			
		}
		 
        break;

	case 42://////////////////////////////////////////////////////////////////////////////
		/*	逆ハンドルブレーキ	*/////////////////////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
	  
  		if(  sensor_inp(MASK11100) ){
			CL_out = 1;
		}
		
		switch( sensor_inp(MASK11111) ){
			case 0:
				CL_out = 0;
				break;
			default:
				break;
		}
		
  		if( ( iAngle <= ( iAngle_In - 1 ) ) || ( cnt1 >= 30 ) ){
			iSetAngle = 130;	//135;
			pattern = 43;
            break;
		}
  
  		servoPwmOut( 70 );
		
		motor_mode_f( F, F );
    	motor_mode_r( B, B );
		
		motor2_f( 40           , diff_fi( 30 ) );	
		motor2_r( diff_ro( 0 ) , -40 );
	 
        break;

	case 43://////////////////////////////////////////////////////////////////////////////
		/*	ハンドルキープ　右センサ反応待ち	*/////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
	  
  		if(  sensor_inp(MASK11100) ){
			CL_out = 1;
		}
		
		switch( sensor_inp(MASK11111) ){
			case 0:
				CL_out = 0;
				break;
			default:
				break;
		}
		
  		if( ( sensor_inp(MASK00011) ) && CL_out == 0 ){
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				pattern = 44;
            	break;
			}
					
        }else{
			cnt_dgsens = 0;
		}
		 
		servoPwmOut( iServoPwm2 );
		
		if( CL_out ) {
			
			motor_mode_f( F, F );
    		motor_mode_r( B, B );
			
			motor2_f( 40           , diff_fi( 30 ) );	
			motor2_r( diff_ro( 0 ) , -40/*-30*/ );
			
		}else{
			
			motor_mode_f( F, F );
    		motor_mode_r( F, B );
			
			motor2_f( 40           ,  diff_fi( 30 ) );	
			motor2_r( diff_ro( 0 ) ,  diff_ri( 0 ) );
		}
	 
        break;
	
	case 44://////////////////////////////////////////////////////////////////////////////
		/*	ハンドルキープ　中央センサ反応待ち	*/////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		//b = sensor_inp(MASK01110);
		//if( b == 0x04 || b == 0x0c ) {
		if( iAD_RL >= 5 && C_get() ){						// ad_R 灰色から白の領域へ
			cnt_dgsens++;
			
				if( cnt_dgsens >= 3 ){
					cnt_dgsens = 0;
					lEncoderLine = lEncoderTotal;
					iSetAngle = i;
					iSensorPattern = 0;
					DG_sup = 1;
					cnt1 = 0;
            		pattern = 45;
            		break;
				}
					
        }else{
			cnt_dgsens = 0;
		}
  
  		//servoPwmOut( iServoPwm2 );
		
		if( iAD_R < 0 ){
			iSetPwm = - iAD_R; // / 2;// * 2;			//20211007
		
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm2 / 4 );
		}
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		motor2_f( 80 ,100 );
		motor2_r( diff_ro( 80 ) ,diff_ri( 50 ) );
	 
        break;	
		
	case 45:///////////////////////////////////////////////////////////////////////////
        /* 右クランククリア処理（サーボ切り返し） *////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////
		
		//if( cnt1 >= 31 /*|| iServoPwm <= -20*/ || iAngle <= -5 ) {
		if( iAD_RL < 0 /*|| L1_get()*/ || ( lEncoderTotal-lEncoderLine >= 100 ) ) {
		//if( ( AD_R - AD_L ) > 0  ) {
		//if( AD_L_get() ) {
			
			cnt_sens ++;
			
			if( cnt_sens >= 3 ){
				cnt_sens = 0;
				lEncoderLine = lEncoderTotal;
				pattern = 47;
				break;
			}
		}else{
			cnt_sens = 0;
		}
		 
		//servoPwmOut( 20 );
		
		iSetPwm = iAD_RL * 6;
		
		if( iSetPwm <= -100 ){
			iSetPwm =  -100;
		}
		if( iSetPwm >= 100 ){
			iSetPwm =  100;
		}
		
		if( L2_get() ){
			servoPwmOut( 80 );
		}else{
			servoPwmOut( iSetPwm );
		}
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		motor2_f( 100 ,100 );
		motor2_r( diff_ro( 80 ) ,diff_ri( 50 ) );
	 
        break;
	
	case 46://///////////////////////////////////////////////////////////////////////////
		/* 少し時間が経つまで待つ（坂道センサ反応防止） *////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 1;
		check_slope = 0;
		Trace_Gain  = 1;
		
		clank_out = 1;
		
		if( cnt1 >= 50 ) { 
            pattern = 47;
			break;
        }
  
  		if( L2_get() ){
			servoPwmOut( 70 );
		}else{	
			servoPwmOut( iServoPwm );
		}
		
		motor_mode_f( B, F );
    	motor_mode_r( F, F );
			
		motor2_f( 30 ,100 );			
		motor2_r( diff_ro( 100 ) ,diff_ri( 100 ) );	
		
        break;

	case 47://///////////////////////////////////////////////////////////////////////////
		/* 少し時間が経つまで待つ *//////////////////////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( sensor_inp(MASK01000) ) {
			if( !clank_out ){
				cnt1 = 0;
			}
            pattern = 46;
			break;
        }
  
		if( lEncoderTotal-lEncoderLine >= 250 ) {    	/* 約10cmたったか？ */
			cnt1 = 0;
			CL_out = 0;
			clank_out = 0;
			st_mode = 0;
			cnt_st = 0;
            pattern = 11;
			break;
        }
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
			
		motor2_f( 100 ,100/*diff_fi( 150 )*/ );
		//motor2_r( diff_ro( 100 ) ,diff_ri( 100 ) );
		motor2_r( 100 ,100 );
		
        break;	

	case 51:////////////////////////////////////////////////////////////////////////////////
        /* 右ハーフライン検出時エンコーダ値記憶 *///////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		//sl_up = 0;
		
		if( LC_No_Sub == LC_No ){
			LC_No_Sub = LC_No + 1;
		}
		
        lEncoderLine2 = lEncoderTotal;
		pattern = 52;
		
		servoPwmOut( 0 );
		RC_in_speed( LC[LC_No_Sub] );
		
        break;
	
	case 52:////////////////////////////////////////////////////////////////////////////////
        /* 右ハーフライン上５カウント走行処理 */////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
	  
  		if( check_crossline() ) {       	/* クロスラインチェック     */
			cnt_crossline++;
		
			if( cnt_crossline >= 2 ){
				cnt_crossline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_crossline = 0;
		}
		
		if( check_leftline() ) {        	/* 左ハーフラインチェック   */
			cnt_leftline++;
			
			if( cnt_leftline >= 2 ){
				cnt_leftline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_leftline = 0;
		}
		
		if( lEncoderTotal-lEncoderLine2 >= 5 ) {
			lEncoderLine2 = lEncoderTotal; 
            pattern = 53;
			break;
        }		
		
		servoPwmOut( 0 );
		RC_in_speed( LC[LC_No_Sub] );
		
        break;

    case 53:////////////////////////////////////////////////////////////////////////////////
        /* 右ハーフライン再確認処理 *///////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
				
		//if( check_rightline() ) { 
/*
		if( R2_get() ) { 
			
			cnt_sens ++;
			
			if( cnt_sens >= 3 ){
				 cnt_sens = 0;
*/				 
	        	lEncoderLine = lEncoderTotal;
				pattern = 54;
/*
				break;
			}
		}else{
			cnt_sens = 0;
		}
		
		if( lEncoderTotal-lEncoderLine2 >= 5 ) {
            pattern = pattern_buff;
			break;
        }	
*/		
		servoPwmOut( 0 );
		RC_in_speed( LC[LC_No_Sub] );
		
        break;
	
	case 54:////////////////////////////////////////////////////////////////////////////////
        /* 右ハーフライン脱出待ちの処理 *///////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		if( check_crossline() ) {       	/* クロスラインチェック     */
			cnt_crossline++;
		
			if( cnt_crossline >= 2 ){
				cnt_crossline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_crossline = 0;
		}
		
		if( check_leftline() ) {        	/* 左ハーフラインチェック   */
			cnt_leftline++;
			
			if( cnt_leftline >= 2 ){
				cnt_leftline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_leftline = 0;
		}
				
		if( !sensor_inp(MASK00001) ) {
			
			DG_sup = 0;
			iSensorPattern = 0;  
			lEncoderLine = lEncoderTotal;
            pattern = 55;
			break;
        }
		
		if( !C_get() || R2_get() ){
			servoPwmOut( 0 );
		}else{
			servoPwmOut( iServoPwm );
		}
		
		RC_in_speed( LC[LC_No_Sub] );
		
        break;

	case 55://////////////////////////////////////////////////////////////////////////////
		/* 右ハーフライン後のトレース（バーをトレース状態に戻す） *///////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		
		r_tako = 0;
		l_tako = 0;
		
		LC_No_Sub = LC_No + 1;
		
		if( slope_get == 1 ){
			
			BarPitch_Max = 0;
			pattern_buff2 = pattern;
			pattern = 101;
            break;
		}
		
		if( lEncoderTotal-lEncoderLine >= /*50*/150 ) {
			
            pattern = 56;
			break;
        }
  
  		/* 誤検出対策 */
		
		if( i > 50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
		}
  
		servoPwmOut( iServoPwm/*_ADL1*/ );
		RC_in_speed( LC[LC_No_Sub] );
		 
        break;
		
    case 56:////////////////////////////////////////////////////////////////////////////////
        /* 中央デジタルセンサの確認 *///////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		LC_No_Sub = LC_No + 1;
		
		if( lEncoderTotal-lEncoderLine >= 1500 ) {
			DG_sup = 1;
			//s_in = iEncoder;
            pattern = 11;
            cnt1 = 0;
			break;
        }
  
  		if( /*!C_get()*/!sensor_inp(MASK11100) ) {
			
			cnt_sens ++;
			
			if( cnt_sens >= 3 ){
				
				cnt_sens = 0;
				RC_speed = iEncoder;
				//iAngle0 = AD_b_avg;
			
			
				switch( LC[LC_No_Sub] ){
					case 0:
						iSetAngle = /*50*/(signed char)data_buff[DF_RCS_ANG1];
						//DsensUp2_Set();
						cnt1 = 0;
	            		pattern = 57;
				  		break;
				  	case 1:
						iSetAngle = /*55*/(signed char)data_buff[DF_RCC_ANG1];
	            		pattern = 57;
				  		break;
					case 2:
						iSetAngle = /*42*/(signed char)data_buff[DF_RCNP_ANG1];
	            		pattern = 57;
				  		break;
					default:
						break;
				}
			}
		}else{
			cnt_sens = 0;
		}
		 
		if( i > 50 ) {
			DG_sup = 1;
            pattern =11;//pattern_buff ;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
		}
		
		if( i <= -10 || i >= 10 || sensor_inp(MASK11011) ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			if( AD_L1 > AD_R1 ){
							
				servoPwmOut( iServoPwm / 2 );
			
			}else{
				
				servoPwmOut( iServoPwm / 4 );
/*				
				if( ( sensor_inp(MASK11111) == 0x10 ) ){
					
					servoPwmOut( 5 );
				
				}else{
									
					servoPwmOut( 0 );
				
				}
*/
			}
		
		}
		 
		//servoPwmOut( iServoPwm / 2 );
		
		RC_in_speed( LC[LC_No_Sub] );
			
        break;

	case 57:////////////////////////////////////////////////////////////////////////////////
        /* 右レーンチェンジ舵切り 全速で右へ切る *//////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		r_tako = 0;
		l_tako = 0;
		
		if( sensor_inp(MASK11110) ) {
            pattern = 56;
			break;
		}
		
		switch( LC[LC_No_Sub] ){
			case 0:
				//if( i >= /*50*/(signed char)data_buff[DF_RCS_ANG1] - 20 ) {
				//if( iAngle >= 5 ) {
				if( cnt1 >= 10 ) {
					LC_No ++;
					LC_No_Sub = LC_No;
				    pattern = 58;
					break;
		        }
		  
		  		motor_mode_f( F, B );
		    	motor_mode_r( B, B );
		
				motor2_f( 0 ,diff_fi( 50 ) );
				motor2_r( 0 ,diff_ri( 0 ) );
				
		  		break;
				
		  	case 1:
				if( i >= /*55*/(signed char)data_buff[DF_RCC_ANG1] - 20 ) {
					LC_No ++;
					LC_No_Sub = LC_No;
				    pattern = 58;
					break;
				}
				
				motor_mode_f( F, B );
		    	motor_mode_r( B, B );
		
				motor2_f( 30 ,diff_fi( 0 ) );
				motor2_r( 20 , -30 );
				
				break;
				
			case 2:
				//if( i >= /*42*/(signed char)data_buff[DF_RCNP_ANG1] - 12 ) {
				if( iAngle >= 8 ) {
					LC_No ++;
					LC_No_Sub = LC_No;
				    pattern = 58;
					break;
		        }
		  
		  		motor_mode_f( F, B );
		    	motor_mode_r( B, B );
		
				motor2_f( 0 ,diff_fi( 50 ) );
				motor2_r( 0 ,diff_ri( 0 ) );
				
				break;
				
			default:
				break;
		}
  
		servoPwmOut( -100 );
		 
        break;
	
	case 58:////////////////////////////////////////////////////////////////////////////////
        /* 右レーンチェンジ舵切り 設定角度近くまで切る（角度指定） *////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( i >= /*50*/(signed char)data_buff[DF_RCS_ANG1] - 5 ) {
				    pattern = 59;
					break;
		        }
		  
		  		servoPwmOut( iServoPwm2 );
		  
		  		motor_mode_f( F, B );
		    	motor_mode_r( B, B );
		
				motor2_f( 30 ,diff_fi( 30 ) );
				motor2_r( 10 ,diff_ri( 50 ) );
				
		  		break;
				
		  	case 1:
				if( i >= /*55*/(signed char)data_buff[DF_RCC_ANG1] - 5 ) {
				    pattern = 59;
					break;
				}
				
				servoPwmOut( iServoPwm2 );
				
				motor_mode_f( F, B );
		    	motor_mode_r( B, B );
		
				motor2_f( 0 ,diff_fi( 0 ) );
				motor2_r( 0 ,diff_ri( 0 ) );
				
				break;
				
			case 2:
				if( i >= /*42*/(signed char)data_buff[DF_RCNP_ANG1] - 5 ) {
				//if( iAngle <= 5 ) {
				    pattern = 59;
					break;
		        }
		  
		  		servoPwmOut( iServoPwm2 );
				
		  		motor_mode_f( F, B );
		    	motor_mode_r( B, B );
				
				if( iEncoder <= 50 ){
					
					motor2_f( 30, diff_fi( 30 ) );
					motor2_r( 10, diff_ri( 50 ) );
					
				}else{
					
					motor2_f( 30, diff_fi( 30 ) );
					motor2_r( 10, diff_ri( 50 ) );
					
				}	
				
		  		break;
				
			default:
				break;
		}
		 
        break;

	case 59:////////////////////////////////////////////////////////////////////////////////
        /* 右レーンチェンジ舵切り　右外デジタルセンサ反応待ち（中央線） *///////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		if( sensor_inp(MASK00001) ) {
			
			 cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				
				switch( LC[LC_No] ){
					case 0:
						iSetAngle = /*30*/(signed char)data_buff[DF_RCS_ANG2];
						pattern = 60;
						break;
					case 1:
						iSetAngle = /*5*/(signed char)data_buff[DF_RCC_ANG2];
						pattern = 60;
						break;
					case 2:
						lEncoderLine = lEncoderTotal;
						iSetAngle = (signed char)data_buff[DF_RCNP_ANG2];
						if( RC_speed >= 57 ){
							iSetAngle = - 20;
						}
						pattern = 60;
						break;
					default:
						break;
				}
            	break;
			}
					
        }else{
			cnt_dgsens = 0;
		}
  
  		servoPwmOut( iServoPwm2 / 2 );
		
		switch( LC[LC_No] ){
			case 0:
				motor_mode_f( F, F );
		    	motor_mode_r( B, B );
		
				motor2_f( 50, diff_fi( 50 ) );
				motor2_r( diff_ro( 50 ), 0 );
				break;
				
			case 1:	
				motor_mode_f( F, F );
		    	motor_mode_r( B, B );
		
				motor2_f( 50, diff_fi( 50 ) );
				motor2_r( diff_ro( 50 ), 0 );
				break;
				
			case 2:
				motor_mode_f( F, F );
    			motor_mode_r( B, B );
				
				if( iEncoder <= 50 ){
					
					motor2_f( 50, diff_fi( 50 ) );
					motor2_r( diff_ro( 50 ), diff_ri( 50 ) );
					
				}else{
					
					motor2_f( 50, diff_fi( 50 ) );
					motor2_r( diff_ro( 50 ), diff_ri( 50 ) );
					
				}	
				
				break;
				
			default:
				break;
		}
		 
        break;
		
	case 60:///////////////////////////////////////////////////////////////////////////////
		/* 舵 Angle2　左デジタルセンサ反応待ち（中央線） 	LC_No: 0（通常）, 1（連続）*///
		/* R1センサ　黒→New Line 左側灰色　進入待ち   		LC_No :2（ポールなし）  *//////
		///////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
			case 1:	
				b = sensor_inp(MASK11111);
				if( b == 0x08 || b == 0x18 || b == 0x10 ) {
			
					cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
				
						switch( LC[LC_No] ){
							case 0:
								iSetAngle = (signed char)data_buff[DF_RCS_ANG3];
								lEncoderLine = lEncoderTotal;
								pattern = 61;
								break;
							case 1:
								pattern = 61;//65;
								break;
							default:
								break;
						}
					}
					
		        }else{
					cnt_dgsens = 0;
				}
	
				servoPwmOut( iServoPwm2 );
			
				motor_mode_f( F, F );
		    	motor_mode_r( F, F );
		
				motor2_f( 50 ,50 );
				motor2_r( diff_ro( 80 ) , diff_ri( 80 ) );
	
		        break;
			
			case 2:
				if( iAD_R <= -5 ){			// R1センサ　黒→左側灰色
				//if( iAngle <= -15 ){
					
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;		
						pattern = 61;
						break;
					}
				}else{
					cnt_sens = 0;
				}
			
				//servoPwmOut( iServoPwm2 );
				servoPwmOut( 100 );
			
				motor_mode_f( B, F );
				motor_mode_r( B, F );
		
				motor2_f( 0   , 50 );
				motor2_r( 20 , diff_ro( 0 ) );
	
		        break;
				
			default:
				break;
		}
		break;
	
	case 61:///////////////////////////////////////////////////////////////////////////////
		/* 舵中央　右デジタルセンサ反応待ち（右外線） 	LC_No: 0（通常） */////////////////
		/* 舵 停止　L2センサ反応待ち(中央線）         	LC_No: 1（連続） */////////////////
		/* R1センサ　New Line 右側灰色に入るまで 		LC_No: 2（ポールなし） *///////////
		///////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( sensor_inp(MASK00011) ) {
			
					cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
				    	pattern = 62;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
		 
				if( ( lEncoderTotal-lEncoderLine >= 300 ) && sensor_inp(MASK11100) ) {
					cnt_dgsens = 0;
					lEncoderLine = lEncoderTotal;
			
				    pattern = 62;
					break;
		        }
	
				servoPwmOut( iServoPwm2 );
				
				motor_mode_f( F, F );
		    	motor_mode_r( F, F );
		
				motor2_f( 60 ,80 );
				motor2_r( 80 ,80 );		
	
		        break;
				
			case 1:
				b = sensor_inp(MASK11111);
				if( b == 0x10 || b == 0x0 ) {
			
					cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
						//iSetAngle = (signed char)data_buff[DF_RC_ANG3];
				
				    	pattern = 63;//66;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
	
				servoPwmOut( 0/*iServoPwm2*/ );
			
				motor_mode_f( F, F );
		    	motor_mode_r( B, B );
		
				motor2_f( 0 ,0 );
				motor2_r( 30 ,50 );	
	
		        break;	
			
			case 2:
				//if( sensor_inp(MASK11111) == 0x04 && iAD_RL >= 5 ) {
				if( iAD_R > 0 ){				// ad_R 白→右側灰色
				
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						iSetAngle = i;
						pattern = 62;
						break;
					}
				}else{
					cnt_sens = 0;
				}
				
				iSetPwm = - iAD_R * 2;
		
				if( iSetPwm <= -80 ){
					iSetPwm =  -80;
				}
				if( iSetPwm >= 80 ){
					iSetPwm =  80;
				}
				servoPwmOut( iSetPwm );
				//servoPwmOut( 100 );
		
				motor_mode_f( B, F );
		    	motor_mode_r( B, F );
		
				motor2_f( 0 ,50 );
				motor2_r( diff_ri( 0 ) ,diff_ro( 0 ) );
				
		        break;
				
			default:
				break;
		}	
		break;
	
	case 62://////////////////////////////////////////////////////////////////////////////////
		/* 右レーンチェンジ舵戻し センサ全消灯反応待ち（右外線） 	LC_No: 0（通常）      *///
		/* センサ基板の右移動確認                      				LC_No: 2（ポールなし）*///
		//////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( ( !sensor_inp(MASK11111)  && ( (AD_R1 >> 2) >= 200 ) ) || sensor_inp(MASK11000) ) {
			
					cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
				
						DsensUp2_Set();
						lEncoderLine = lEncoderTotal;
				    	pattern = 63;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
				
				if( iAngle <= 10 ){
					servoPwmOut( 70 );
				}else{
					servoPwmOut( 30 );
				}
		
				motor_mode_f( B, F );
		    	motor_mode_r( B, F );
		
				motor2_f( diff_fi( 60 )   ,30 );
				motor2_r( diff_ri( 60 ) ,diff_ro( 0 ) );
	
		        break;
			
			case 2:
				if(iAD_RL >= 5 ){
					
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						pattern = 63;
						break;
					}
				}else{
					cnt_sens = 0;
				}
				
				servoPwmOut( iServoPwm2 );
		
				motor_mode_f( B, F );
		    	motor_mode_r( B, F );
		
				motor2_f( 0 ,50 );
				motor2_r( diff_ri( 0 ) ,diff_ro( 0 ) );
				
				break;
			
			default:
				break;
				
		}
		break;
				
	
	case 63:////////////////////////////////////////////////////////////////////////////////////
		/* 右レーンチェンジ舵戻し Cセンサ反応待ち　                     LC_No: 0（通常）*///////
		/* 右レーンチェンジ舵戻し(PWM指定)  C反応まで左へ切る（中央線） LC_No: 1（連続）*///////
		/* New Line への収束処理   										LC_No: 2（ポールなし）*/
		////////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( sensor_inp(MASK00011) ) {
					
					cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
					    pattern = 62;
						break;
					}
		        }else{
					cnt_dgsens = 0;
				}
		  
				if( i <= -10 && ( L1_get() || C_get() ) ) {
			
					cnt_sens++;
			
					if( cnt_sens >= 2 ){
						cnt_sens = 0;
						DsensUp2_ReSet();
				    	pattern = 64;
		            	break;
					}
					
		        }else{
					cnt_sens = 0;
				}
  
		  		if( lEncoderTotal-lEncoderLine >= 400 ) {
					DsensUp2_ReSet();
				    pattern = 64;
					break;
		        }
	
				if( i <= -60 ){
					servoPwmOut( -1 );
				}else{
					servoPwmOut( 5 );
				}
		
				motor_mode_f( F, F );
		    	motor_mode_r( B, F );
		
				motor2_f( diff_fi( 100 ) ,20 );
				motor2_r( diff_ri( 90 ) ,diff_ro( 0 ) );
	
		        break;
			
			case 1:
				if( i <= -10 && sensor_inp(MASK01100) ) {
			
					cnt_dgsens++;
			
					if( cnt_dgsens >= 2 ){
						cnt_dgsens = 0;
				    	pattern = 64;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
				
				if( iAngle <= 10 || sensor_inp(MASK11111) == 0x0 ){			//20221223
					servoPwmOut( 70 );
				}else{
					servoPwmOut( 20 );
				}
				/*
				if( sensor_inp(MASK11111) == 0 ){
					servoPwmOut( 70 );
				}else if( i <= -40 || L1_get() ){
					servoPwmOut( 3 );
				}else{
					servoPwmOut( 50 );
				}
				*/
		
				motor_mode_f( B, F );
		    	motor_mode_r( B, F );
		
				motor2_f( diff_fi( 20 ) ,30 );
				motor2_r( diff_ri( 50 ) ,diff_ro( 0 ) );
	
		        break;
			
			case 2:
				if(iAD_RL < -3 ){
					
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						lEncoderLine = lEncoderTotal;
						cnt1 = 0;
						iSensorPattern = 0;
						DG_sup = 1;
						iSetAngle =  (signed char)data_buff[DF_RCNP_ANG3];
						pattern = 66;
						break;
					}
				}else{
					cnt_sens = 0;
				}
				
				if( C_get() ){
					
					iSetPwm = iAD_RL * 4;
		
					if( iSetPwm <= -100 ){
						iSetPwm =  -100;
					}
					if( iSetPwm >= 100 ){
						iSetPwm =  100;
					}
					servoPwmOut( iSetPwm );
				
				}else{
					servoPwmOut( 90 );
				}
		
				motor_mode_f( B, F );
		    	motor_mode_r( B, F );
		
				motor2_f( 0 ,80 );
				motor2_r( diff_ri( 50 ) ,diff_ro( 100 ) );
	
		        break;
			
			default:
				break;
		
		}
		break;				
	
	case 64:///////////////////////////////////////////////////////////////////////////////
		/* 右レーンチェンジ舵戻し 逆ハンドルブレーキ　トレース収束処理　全LC_No処理 *//////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		
		switch( LC[LC_No] ){
			case 0:
			
				if( C_get() && iAD_RL <= -3 ){
					Center_Set = 1;
				}
				
				if( iAD_RL >= -5 ){
					iSetPwm = -3;
				}else{
					iSetPwm = - iAD_RL_abs << /*2*/1;
				}
		
				if( iSetPwm <= -100 ){
					iSetPwm =  -100;
				}
				if( iSetPwm >= 100 ){
					iSetPwm =  100;
				}
				servoPwmOut( iSetPwm );
				
				if( ( Center_Set && iAD_RL >= 0 ) || sensor_inp(MASK00001) ){
					DG_sup = 1;
					cnt1 = 0;
					Center_Set = 0;
			
				    pattern = 65;
					break;
		        }
		
				motor_mode_f( F, F );
		    	motor_mode_r( B, F );
		
				motor2_f( diff_fi( 100 ) , 20 );
				motor2_r( diff_ri( 90 )  ,diff_ro( 0 ) );
	
		        break;
		
			case 1:
				if( C_get() && iAD_RL <= -3 ){
					Center_Set = 1;
				}
				
				if( iAD_RL >= -5 ){
					iSetPwm = -10;
				}else{
					iSetPwm = - iAD_RL_abs << /*2*/1;
				}
		
				if( iSetPwm <= -100 ){
					iSetPwm =  -100;
				}
				if( iSetPwm >= 100 ){
					iSetPwm =  100;
				}
				servoPwmOut( iSetPwm );
				
				if( ( Center_Set && C_get() && iAD_RL >= 0 && iAngle < 0 ) || sensor_inp(MASK00001) ){
					DG_sup = 1;
					cnt1 = 0;
					Center_Set = 0;
			
				    pattern = 65;
					break;
		        }
		
				motor_mode_f( F, B );
		    	motor_mode_r( B, F );
		
				motor2_f( 50/*diff_fi( 20 )*/ ,0 );
				motor2_r( diff_ri( 0 ) ,diff_ro( 0 ) );
	
		        break;
			
			case 2:
				if( iServoPwm < 0 ){
					pattern = 65;
					break;
		        }
				
				if( iAD_RL < 0 ){
					
					iSetPwm = 100 + iAD_RL;
					
					if( iSetPwm <= 0 ){
						iSetPwm =  0;
					}
					
					servoPwmOut( iSetPwm );
					
				}else{
					
					servoPwmOut( 80 );
				}
		  		
				motor_mode_f( F, F );
		    	motor_mode_r( F, F );
		
				motor2_f( diff_fi( 0 ) ,80 );
				motor2_r( diff_ri( 100 ) ,diff_ro( 100 ) );
				
				break;
			
			default:
				break;
		
		}
		break;
	
	case 65://///////////////////////////////////////////////////////////////////////////////
		/* （フロントアウトブレーキ） *//////////////////////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( i >= -30 ) { 
			lEncoderLine = lEncoderTotal;
            pattern = 66;
			break;
        }
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		if( iAngle > 0 ){
		
			motor2_f( diff_fi( 30 ), 30 );
			motor2_r( diff_ri( 0 ), diff_ro( 30 ) );
		
		}else{
			
			motor2_f( 100, 80 );
			motor2_r( diff_ri( 80 ), diff_ro( 80 ) );
		
		}
			 
		break;
		
	case 66:////////////////////////////////////////////////////////////////////////////////
		/* （バーをトレース状態に戻す） *///////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( ( lEncoderTotal-lEncoderLine >= 300 ) /*|| st*/ ) {
		//if( iAngle >= 0 && st ) {
			//s_in = iEncoder;
			st_mode = 0;
			cnt_st = 0;
            pattern = 11;
            cnt1 = 0;
			break;
        }
		
		if( i > 50 ) {
			//s_in = iEncoder;
            pattern = 11;
			cnt1 = 0;
			break;
        } 
  
  		/*if( i < -50 ) {
            pattern = 11;
			cnt1 = 0;
			break;
		}*/
		
  
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		motor2_f( 100 ,80 );
		motor2_r( diff_ri( 100 ) ,diff_ro( 50 ) );
		
        break;
		
	case 71:////////////////////////////////////////////////////////////////////////////////
        /* 左ハーフライン検出時エンコーダ値記憶 *///////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		//sl_up = 0;
		
		if( LC_No_Sub == LC_No ){		
			LC_No_Sub = LC_No + 1;
		}	
		
        lEncoderLine2 = lEncoderTotal;
		pattern = 72;
		
		servoPwmOut( 0 );
		RC_in_speed( LC[LC_No_Sub] );
		
        break;
	
	case 72:////////////////////////////////////////////////////////////////////////////////
        /* 左ハーフライン上５カウント走行処理 */////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
  
  		if( check_crossline() ) {       	/* クロスラインチェック     */
			cnt_crossline++;
		
			if( cnt_crossline >= 2 ){
				cnt_crossline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_crossline = 0;
		}
		
		if( check_rightline() ) {        	/* 右ハーフラインチェック   */
			cnt_rightline++;
			
			if( cnt_rightline >= 2 ){
				cnt_rightline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_rightline = 0;
		}
		
		if( lEncoderTotal-lEncoderLine2 >= 5 ) {
			lEncoderLine2 = lEncoderTotal; 
            pattern = 73;
			break;
        }
		
		servoPwmOut( 0 );
		RC_in_speed( LC[LC_No_Sub] );
		
        break;

    case 73:////////////////////////////////////////////////////////////////////////////////
        /* 左ハーフライン再確認処理 *///////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
				
		//if( check_leftline() ) {  
/*
		if( L2_get() ) {  
			
			cnt_sens ++;
			
			if( cnt_sens >= 3 ){
				 cnt_sens = 0;
*/				 
	        	lEncoderLine = lEncoderTotal;
				pattern = 74;
/*
				break;
			}
		}else{
			cnt_sens = 0;
		}
		
		if( lEncoderTotal-lEncoderLine2 >= 5 ) { 
            pattern = pattern_buff;
			break;
        }	
*/		
		servoPwmOut( 0 );
		RC_in_speed( LC[LC_No_Sub] );
		
        break;
	
	case 74:////////////////////////////////////////////////////////////////////////////////
        /* 左ハーフライン脱出待ちの処理 *///////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		if( check_crossline() ) {       	/* クロスラインチェック     */
			cnt_crossline++;
		
			if( cnt_crossline >= 2 ){
				cnt_crossline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_crossline = 0;
		}
		
		if( check_rightline() ) {        	/* 右ハーフラインチェック   */
			cnt_rightline++;
			
			if( cnt_rightline >= 2 ){
				cnt_rightline = 0;
				pattern = 21;											
				break;	
			}
		
		}else{
			cnt_rightline = 0;
		}
				
		if( !sensor_inp(MASK10000) ) {
			 
			DG_sup = 0;
			iSensorPattern = 0;  
			lEncoderLine = lEncoderTotal;
            pattern = 75;
			break;
        }
		
		if( !C_get() || L2_get() ){
			servoPwmOut( 0 );
		}else{
			servoPwmOut( iServoPwm );
		}
			
		RC_in_speed( LC[LC_No_Sub] );
		
        break;
		
	case 75:///////////////////////////////////////////////////////////////////////////////
		/* 左ハーフライン後のトレース（バーをトレース状態に戻す） *////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		
		r_tako = 0;
		l_tako = 0;
		
		LC_No_Sub = LC_No + 1;
		
		if( slope_get == 1 ){
			
			BarPitch_Max = 0;
			pattern_buff2 = pattern;
			pattern = 101;
            break;
		}
		
		if( lEncoderTotal-lEncoderLine >= /*50*/150 ) { 
			
            pattern = 76;
			break;
        }
  
  		/* 誤検出対策 */
		
		if( i > 50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
		}
  
		servoPwmOut( iServoPwm );
		RC_in_speed( LC[LC_No_Sub] );
		 
        break;
		
    case 76:///////////////////////////////////////////////////////////////////////////////
        /* 中央デジタルセンサの確認 *//////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		LC_No_Sub = LC_No + 1;
		
		if( lEncoderTotal-lEncoderLine >= 1500 ) {
			//s_in = iEncoder;
			DG_sup = 1;
            pattern = 11;
            cnt1 = 0;
			break;
        }
  
  		if( /*!C_get()*/!sensor_inp(MASK00111) ) {
			
			cnt_sens ++;
			
			if( cnt_sens >= 3 ){
				
				cnt_sens = 0;
				RC_speed = iEncoder;
				//iAngle0 = AD_b_avg;
			
				switch( LC[LC_No_Sub] ){
					case 0:
						iSetAngle = /*-50*/- (signed char)data_buff[DF_RCS_ANG1];
						//DsensUp2_Set();
						cnt1 = 0;
	            		pattern = 77;
				  		break;
				  	case 1:
						iSetAngle = /*-55*/- (signed char)data_buff[DF_RCC_ANG1];
	            		pattern = 77;
				  		break;
					case 2:
						iSetAngle = /*-42*/- (signed char)data_buff[DF_RCNP_ANG1];
	            		pattern = 77;
				  		break;
					default:
						break;
				}
			}
		}else{
			cnt_sens = 0;
		}
		 
		/* 誤検出対策 */
		
		if( i > 50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -50 ) {
			DG_sup = 1;
            pattern = 11;//pattern_buff;
			cnt1 = 0;
			break;
		}
		
		if( i <= -10 || i >= 10 || sensor_inp(MASK11011) ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			if( AD_L1 < AD_R1 ){
			
				servoPwmOut( iServoPwm / 2 );
			
			}else{
				
				servoPwmOut( iServoPwm / 4 );
/*				
				if( ( sensor_inp(MASK11111) == 0x01 ) ){
					
					servoPwmOut( -5 );
				
				}else{
									
					servoPwmOut( 0 );
				
				}
*/			
			}
		
		}

		//servoPwmOut( iServoPwm / 2 );
		
		RC_in_speed( LC[LC_No_Sub] );
		
        break;
		
	case 77://////////////////////////////////////////////////////////////////////////////
        /* 左レーンチェンジ舵切り 全速で左へ切る *////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		r_tako = 0;
		l_tako = 0;
		
		if( sensor_inp(MASK01111) ) {
            pattern = 76;
			break;
		}
		
		switch( LC[LC_No_Sub] ){
			case 0:
				//if( i <= /*-50*/-(signed char)data_buff[DF_RCS_ANG1] + 20 ) {
				//if( iAngle >= 5 ) {
				if( cnt1 >= 10 ) {
					LC_No ++;
					LC_No_Sub = LC_No;
				    pattern = 78;
					break;
		        }	
		  
				motor_mode_f( B, F );
		    	motor_mode_r( B, B );
		
				motor2_f( diff_fi( 50 ) ,0 );
				motor2_r( diff_ri( 0 )  ,0 );
		
		  		break;
				
		  	case 1:
				if( i <= /*-55*/-(signed char)data_buff[DF_RCC_ANG1] + 20 ) {
					LC_No ++;
					LC_No_Sub = LC_No;
				    pattern = 78;
					break;
		        }
		  
		  		motor_mode_f( B, F );
		    	motor_mode_r( B, B );
		
				motor2_f( diff_fi( 0 ) , 30 );
				motor2_r( -30  , 20 );
		
		  		break;
				
		 	case 2:
				//if( i <= /*-42*/-(signed char)data_buff[DF_RCNP_ANG1] + 12 ) {
				if( iAngle >= 8 ) {
					LC_No ++;
					LC_No_Sub = LC_No;
				    pattern = 78;
					break;
		        }
		  
		  		motor_mode_f( B, F );
		    	motor_mode_r( B, B );
		
				motor2_f( diff_fi( 50 ) ,0 );
				motor2_r( diff_ri( 0 )  ,0 );
				
		  		break;
				
			default:
				break;
		}
  
  		servoPwmOut( 100 /*iServoPwm2*/ );
   
        break;
	
	case 78://////////////////////////////////////////////////////////////////////////////
        /* 左レーンチェンジ舵切り 設定角度近くまで切る（角度指定） *//////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( i <= /*-50*/-(signed char)data_buff[DF_RCS_ANG1] + 5 ) {
				    pattern = 79;
					break;
		        }
		  
		  		servoPwmOut( iServoPwm2 );
		  
				motor_mode_f( B, F );
		    	motor_mode_r( B, B );
		
				motor2_f( diff_fi( 30 ) ,30 );
				motor2_r( diff_ri( 50 )  ,10 );
				
		  		break;
				
		  	case 1:
				if( i <= /*-55*/-(signed char)data_buff[DF_RCC_ANG1] + 5 ) {
				    pattern = 79;
					break;
		        }
		  
		  		servoPwmOut( iServoPwm2 );
		  
		  		motor_mode_f( B, F );
		    	motor_mode_r( B, B );
		
				motor2_f( diff_fi( 0 ) ,0 );
				motor2_r( diff_ri( 0 ) ,0 );
				
		  		break;
				
			case 2:
				if( i <= /*-42*/-(signed char)data_buff[DF_RCNP_ANG1] + 5 ) {
				    pattern = 79;//191;
					break;
		        }
		  
		  		servoPwmOut( iServoPwm2 );
		  
		  		motor_mode_f( B, F );
		    	motor_mode_r( B, B );
		
				if( iEncoder <= 50 ){
					
					motor2_f( diff_fi( 30 ) ,30 );
					motor2_r( diff_ri( 50 ) ,10 );
					
				}else{
					
					motor2_f( diff_fi( 30 ) ,30 );
					motor2_r( diff_ri( 50 ) ,10 );
				
				}					
				
		  		break;
				
			default:
				break;
		}
   
        break;

	case 79://////////////////////////////////////////////////////////////////////////////
        /* 左レーンチェンジ舵切り 左外デジタルセンサ反応待ち（中央線） *//////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		if( sensor_inp(MASK10000) ) {
			
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				
				switch( LC[LC_No] ){
					case 0:
						iSetAngle = /*-30*/-(signed char)data_buff[DF_RCS_ANG2];
						pattern = 80;
						break;
					case 1:
						iSetAngle = /*-5*/-(signed char)data_buff[DF_RCC_ANG2];
						pattern = 80;
						break;
					case 2:
						lEncoderLine = lEncoderTotal;
						iSetAngle = - (signed char)data_buff[DF_RCNP_ANG2];
						if( RC_speed >= 57 ){
							iSetAngle = 20;
						}
					    pattern = 80;
						break;
					default:
						break;
				}
            	break;
			}
					
        }else{
			cnt_dgsens = 0;
		}
  
  		servoPwmOut( iServoPwm2 / 2 );
		
		switch( LC[LC_No] ){
			case 0:
				motor_mode_f( F, F );
    			motor_mode_r( B, B );
		
				motor2_f( diff_fi( 50 ) , 50 );
				motor2_r( 0, diff_ro( 50 ) );
				break;
				
			case 1:
				motor_mode_f( F, F );
    			motor_mode_r( B, B );
		
				motor2_f( diff_fi( 50 ) , 50 );
				motor2_r( 0, diff_ro( 50 ) );
				break;
				
			case 2:
				motor_mode_f( F, F );
    			motor_mode_r( B, B );
				
				if( iEncoder <= 50 ){
					
					motor2_f( diff_fi( 50 ) , 50 );
					motor2_r(  diff_ri( 50 ), diff_ro( 50 ) );
					
				}else{
					
					motor2_f( diff_fi( 50 ) , 50 );
					motor2_r(  diff_ri( 50 ), diff_ro( 50 ) );
					
				}
				break;
				
			default:
				break;
		}	
   
        break;
		
	case 80://///////////////////////////////////////////////////////////////////////////////
		/* 舵 Angle2　右デジタルセンサ反応待ち（中央線） 	LC_No: 0（通常）, 1（連続） *////
		/* L1センサ　黒→New Line 右側灰色　進入待ち   		LC_No :2（ポールなし）  *////////
		/////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
			case 1:
				b = sensor_inp(MASK11111);
				if( b == 0x02 || b == 0x03 || b == 0x01 ) {
			
					cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
				
						switch( LC[LC_No] ){
							case 0:
								iSetAngle = -(signed char)data_buff[DF_RCS_ANG3];
								lEncoderLine = lEncoderTotal;
								pattern = 81;
								break;
							case 1:
								pattern = 81;//85;
								break;
							default:
								break;
						}
					}
					
		        }else{
					cnt_dgsens = 0;
				}
		
				servoPwmOut( iServoPwm2 );
		
				motor_mode_f( F, F );
		    	motor_mode_r( F, F );
		
				motor2_f( 50 ,50 );	
				motor2_r( diff_ri( 80 ), diff_ro( 80 ) );
		
		        break;
			
			case 2:
				if( iAD_L <= -5 ){			// L1センサ　黒→右側灰色
				//if( iAngle <= -15 ){
					
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						pattern = 81;
						break;
					}
				}else{
					cnt_sens = 0;
				}
			
				//servoPwmOut( iServoPwm2 );
				servoPwmOut( -100 );
			
				motor_mode_f( F, B );
				motor_mode_r( F, B );
			
				motor2_f( 50   , 0 );
				motor2_r( diff_ro( 0 ) , 20 );
		
		        break;
			
			default:
				break;
		}
		break;
					
	
	case 81://///////////////////////////////////////////////////////////////////////////////
		/* 舵中央　左デジタルセンサ反応待ち（左外線） 	LC_No: 0（通常） *///////////////////
		/* 舵 停止  R2センサ反応待ち(中央線）         	LC_No: 1（連続） *///////////////////
		/* L1センサ　New Line 左側灰色に入るまで       	LC_No: 2（ポールなし） */////////////
		/////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( sensor_inp(MASK11000) ) {
			
					 cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
				    	pattern = 82;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
		
				if( ( lEncoderTotal-lEncoderLine >= 300 ) && sensor_inp(MASK00111) ) {
					cnt_dgsens = 0;
					lEncoderLine = lEncoderTotal;
			
				    pattern = 82;
					break;
		        }
		
				servoPwmOut( iServoPwm2 );
				
				motor_mode_f( F, F );
		    	motor_mode_r( F, F );
		
				motor2_f( 80 ,60 );	
				motor2_r( 80 ,80 );		
		
		        break;
			
			case 1:
				b = sensor_inp(MASK11111);
				if( b == 0x01 || b == 0x0 ) {
			
					 cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
						//iSetAngle = - (signed char)data_buff[DF_RC_ANG3];
				
				    	pattern = 83;//86;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
		
				servoPwmOut( 0/*iServoPwm2*/ );
		
				motor_mode_f( F, F );
		    	motor_mode_r( B, B );
		
				motor2_f( 0 ,0 );	
				motor2_r( 50 ,30 );	
		
		        break;
			
			case 2:						
				if( iAD_L > 0 ){				// ad_L 白→左側灰色
				
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						iSetAngle = i;
						pattern = 82;
						break;
					}
				}else{
					cnt_sens = 0;
				}
	
				iSetPwm = iAD_L * 2;
		
				if( iSetPwm <= -80 ){
					iSetPwm =  -80;
				}
				if( iSetPwm >= 80 ){
					iSetPwm =  80;
				}
				servoPwmOut( iSetPwm );
				//servoPwmOut( -100 );
		
				motor_mode_f( F, B );
		    	motor_mode_r( F, B );
		
				motor2_f( 50 ,0 );	
				motor2_r( diff_ro( 0 ) ,diff_ri( 0 ) );	
		
		        break;
			
			default:
				break;
		}	
		break;
	
	case 82://////////////////////////////////////////////////////////////////////////////////
		/* 左レーンチェンジ舵戻し センサ全消灯反応待ち（左外線） 	LC_No: 0（通常） *////////
		/* センサ基板の左移動確認                       			LC_No: 2（ポールなし）*///
		//////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( ( !sensor_inp(MASK11111) && ( (AD_R1 >> 2) >= 200 ) ) || sensor_inp(MASK00011)  ) {
			
					 cnt_dgsens++;
			
					if( cnt_dgsens >= 3 ){
						cnt_dgsens = 0;
				
						DsensUp2_Set();
						lEncoderLine = lEncoderTotal;
				    	pattern = 83;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
	
				if( iAngle <= 10 ){
					servoPwmOut( -70 );
				}else{
					servoPwmOut( -30 );
				}
				
				motor_mode_f( F, B );
		    	motor_mode_r( F, B );
		
				motor2_f( 30,  diff_fi( 60 ) );	
				motor2_r( diff_ro( 0 ) , diff_ri( 60 ) );
			 	
				break;
			
			case 2:
				if(iAD_RL <=- 5 ){				// センサ基板左移動
				
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						pattern = 83;
						break;
					}
				}else{
					cnt_sens = 0;
				}
				
				servoPwmOut( iServoPwm2 );
		
				motor_mode_f( F, B );
		    	motor_mode_r( F, B );
		
				motor2_f( 50 ,0 );
				motor2_r( diff_ro( 0 ) ,diff_ri( 0 ) );
				
				break;
			
			default:
				break;
		}
		break;
	
	case 83:////////////////////////////////////////////////////////////////////////////////////
		/* 左レーンチェンジ舵戻し Cセンサ反応待ち　                     LC_No: 0（通常）*///////
		/* 左レーンチェンジ舵戻し(PWM指定)  C反応まで左へ切る（中央線） LC_No: 1（連続）*///////
		/* New Line への収束処理            							LC_No: 2（ポールなし）*/
		////////////////////////////////////////////////////////////////////////////////////////
		
		switch( LC[LC_No] ){
			case 0:
				if( sensor_inp(MASK11000) ) {
					
					cnt_dgsens++;
			
					if( cnt_dgsens >= 2 ){ 
						cnt_dgsens = 0;
					    pattern = 82;
						break;
					}
		        }else{
					cnt_dgsens = 0;
				}
			
				if( i >= 10 && ( R1_get() || C_get() ) ) {
			
					 cnt_sens++;
			
					if( cnt_sens >= 2 ){
						cnt_sens = 0;
						DsensUp2_ReSet();
				    	pattern = 84;
		            	break;
					}
					
		        }else{
					cnt_sens = 0;
				}
  
		  		if( lEncoderTotal-lEncoderLine >= 400 ) { 
					DsensUp2_ReSet();
				    pattern = 84;
					break;
		        }
	
				if( i >= 60 ){
					servoPwmOut( 1 );
				}else{
					servoPwmOut( -5 );
				}
				
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
		
				motor2_f( 20, diff_fi( 100 ) );	
				motor2_r( diff_ro( 0 ) , diff_ri( 90 ) );
			 	
				break;
			
			case 1:
				if( i >= 10 && sensor_inp(MASK00110) ) {
			
					 cnt_dgsens++;
			
					if( cnt_dgsens >= 2 ){
						cnt_dgsens = 0;
				    	pattern = 84;
		            	break;
					}
					
		        }else{
					cnt_dgsens = 0;
				}
				
				if(iAngle <= 10 || sensor_inp(MASK11111) == 0x0 ){			//20221223
					servoPwmOut( -70 );
				}else{
					servoPwmOut( -20 );
				}
	
				motor_mode_f( F, B );
		    	motor_mode_r( F, B );
		
				motor2_f( 30            , diff_fi( 20 ) );	
				motor2_r( diff_ro( 0 ) , diff_ri( 50 ) );
			 	
				break;
			
			case 2:
				if(iAD_RL > 3 ){
					
					cnt_sens ++;
					
					if( cnt_sens >= 2 ){
						
						cnt_sens = 0;
						lEncoderLine = lEncoderTotal;
						cnt1 = 0;
						iSensorPattern = 0;
						DG_sup = 1;
						iSetAngle = - (signed char)data_buff[DF_RCNP_ANG3];
						pattern = 86;
						break;
					}
				}else{
					cnt_sens = 0;
				}
				
				if( C_get() ){
				
					iSetPwm = iAD_RL * 4;
		
					if( iSetPwm <= -100 ){
						iSetPwm =  -100;
					}
					if( iSetPwm >= 100 ){
						iSetPwm =  100;
					}
					servoPwmOut( iSetPwm );
				
				}else{
					servoPwmOut( -90 );
				}
			
				motor_mode_f( F, B );
			    motor_mode_r( F, B );
		
				motor2_f( 80, 0 );
				motor2_r( diff_ro( 100 ), diff_ri( 50 ) );
	
		        break;
			
			default:
				break;
		
		}
		break;
	
	case 84:///////////////////////////////////////////////////////////////////////////////
		/* 左レーンチェンジ舵戻し 逆ハンドルブレーキ　トレース収束処理　全LC_No処理 *//////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		
		switch( LC[LC_No] ){
			case 0:
			
				if( C_get() && iAD_RL >= 3 ){
					Center_Set = 1;
				}
				
				if( iAD_RL <= 5 ){
					iSetPwm = 3;
				}else{
					iSetPwm = iAD_RL_abs << 2;
				}
		
				if( iSetPwm <= -100 ){
					iSetPwm =  -100;
				}
				if( iSetPwm >= 100 ){
					iSetPwm =  100;
				}
				servoPwmOut( iSetPwm );

				
				if( ( Center_Set && iAD_RL <= 0 ) || sensor_inp(MASK10000) ){
					DG_sup = 1;
					cnt1 = 0;
					Center_Set = 0;
			
				    pattern = 85;
					break;
		        }
							
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
		
				motor2_f( 20 , diff_fi( 100 ) );
				motor2_r( diff_ro( 0 ), diff_ri( 90 ) );
	
		        break;
			
			case 1:
				if( C_get() && iAD_RL >= 3 ){
					Center_Set = 1;
				}
				
				if( iAD_RL <= 5 ){
					iSetPwm = 10;
				}else{
					iSetPwm = iAD_RL_abs << 2;
				}
		
				if( iSetPwm <= -100 ){
					iSetPwm =  -100;
				}
				if( iSetPwm >= 100 ){
					iSetPwm =  100;
				}
				servoPwmOut( iSetPwm );

				
				if( ( Center_Set && C_get() && iAD_RL <= 0 && iAngle < 0 ) || sensor_inp(MASK10000) ){
					DG_sup = 1;
					cnt1 = 0;
					Center_Set = 0;
			
				    pattern = 85;
					break;
		        }
	
				motor_mode_f( B, F );
		    	motor_mode_r( F, B );
		
				motor2_f( 0            , 50/*diff_fi( 20 )*/ );	
				motor2_r( diff_ro( 0 ) , diff_ri( 0 ) );
			 	
				break;
			
			case 2:
				if( iServoPwm > 0 ){
					lEncoderLine = lEncoderTotal;
					pattern = 85;
					break;
		        }
		  
		  		//servoPwmOut( iServoPwm2 );
				
				if( iAD_RL > 0 ){
					
					iSetPwm = 100 - iAD_RL;
		
					if( iSetPwm <= 0 ){
						iSetPwm =  0;
					}
					servoPwmOut( - iSetPwm );
				}else{
					servoPwmOut( -80 );
				}
		
				motor_mode_f( F, F );
			    motor_mode_r( F, F );
		
				motor2_f( 80, diff_fi( 0 ) );
				motor2_r( diff_ro( 100 ), diff_ri( 100 ) );
	
		        break;
			
			default:
				break;	
		
		}
		break;
	
	case 85:///////////////////////////////////////////////////////////////////////////////
		/* （フロントアウトブレーキ） *////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( i <= 30 || ( lEncoderTotal-lEncoderLine >= 200 )  ) {
			lEncoderLine = lEncoderTotal;
            pattern = 86;
			break;
        }
  
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		if( iAngle > 0 ){
		
			motor2_f( 30 ,diff_fi( 30 ) );
			motor2_r( diff_ro( 30 ) ,diff_ri( 0 ) );
		
		}else{
			
			motor2_f( 80 , 100/*diff_fi( 80 )*/ );
			motor2_r( diff_ro( 80 ) ,diff_ri( 80 ) );
		
		}
		
		break;
		
	case 86:////////////////////////////////////////////////////////////////////////////////
		/* （バーをトレース状態に戻す） *///////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( ( lEncoderTotal-lEncoderLine >= 300 ) /*|| st*/ ) { 
		//if( iAngle >= 0 && st ) { 
			//s_in = iEncoder;
			st_mode = 0;
			cnt_st = 0;
            pattern = 11;
            cnt1 = 0;
			break;
        }
		
		/*if( i > 50 ) {
            pattern = 11;
			cnt1 = 0;
			break;
        }*/ 
  
  		if( i < -50 ) {
			//s_in = iEncoder;
            pattern = 11;
			cnt1 = 0;
			break;
		}
  
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		motor2_f( 80 ,100 );
		motor2_r( diff_ro( 50 ) ,diff_ri( 100 ) );
		
        break;
		
	case 101://////////////////////////////////////////////////////////////////////////////
		/* 坂下検出ブレーキ処理 *//////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 1;
		
		BarPitch = getBarPitch();
		
		if( BarPitch > BarPitch_Max ){
			BarPitch_Max = 	BarPitch;
		}	
		
		if( BarPitch <= ( BarPitch_Max - 5 ) ) {
			lEncoderSL_BT = lEncoderTotal;
            pattern = 102;
			break;
        }
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor2_f( -100 ,-100 );		
		motor2_r( -50 ,-50 );
		  
  		break;
	
	case 102://///////////////////////////////////////////////////////////////////////////////
		/* 車体が下り終わるまでの走行 *///////////////////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 0;
		check_slope = 0;
		
		if( slope_get != 1 ){
			pattern = pattern_buff2;
			break;
		}
		
		servoPwmOut( iServoPwm );
		 		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor6_f( data_buff[DF_CNT_SL_BOT]/*45*/ ,100 ,100 );		
		motor2_r( -50 ,-50 );
		  
  		break;
	
	case 112:///////////////////////////////////////////////////////////////////////////////
		/* 坂上直線 *///////////////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 0;			// 坂上直線
		//Trace_Gain  = 1;			// 坂上曲線
		
		if( i <= -15 || i >= 15 ){
			cnt_sl_st = 2;
		}
		
		if( iEncoder >= Down_SP ){
			Down_SP = iEncoder;
		}
			
		
		if( i > 30 ) {
			
			st_mode = 0;
			cnt_cc = 0;	
            pattern = 15;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -30 ) {
			
			st_mode = 0;
            cnt_cc = 0;
			pattern = 12;
			cnt1 = 0;
			break;
		}
		
		if( !sensor_inp(MASK11111) ) {
			
				iSetPwm = iServoPwm /** 16*/;
				if( iSetPwm <= -100 ){
					iSetPwm =  -100;
				}
				if( iSetPwm >= 100 ){
					iSetPwm =  100;
				}
				servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm );
		
		}
		
		switch( cnt_sl_st ){
			case 1:
				pattern = 11;
				//Basic_run_power( i );
				break;
			
			case 2:				
				Basic_run_power_SL_ST( i );
				break;
			
			default:
				Basic_run_power_SL_ST( i );
				break;
		}
		
		if( lEncoderTotal-lEncoderLine >= 1500 ) {
			
            pattern = 11;
			cnt1 = 0;
			break;
		}
			
		break;
	
	case 115://////////////////////////////////////////////////////////////////////////
        	/* 左カーブ進入ヨーレート操作 *////////////////////////////////////////////
			///////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( iAngle >= 5 ){
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		if( R == 450 ){
			
			switch( iAngle ){
				case 0:
					servoPwmOut( 100 );
				case 1:	
					servoPwmOut( 80 );
					break;
				case 2:
					servoPwmOut( 80 );
					break;
				case 3:
					servoPwmOut( 60 );
					break;
				case 4:
					servoPwmOut( 50 );
					break;
				default:
					servoPwmOut( 100 );
					break;
			}
						
		}else{
						
			switch( iAngle ){
				case 0:
					servoPwmOut( 50 );
				case 1:	
					servoPwmOut( 30 );
					break;
				case 2:
					servoPwmOut( 20 );
					break;
				case 3:
					servoPwmOut( 20 );
					break;
				case 4:
					servoPwmOut( 10 );
					break;
				default:
					servoPwmOut( 50 );
					break;
			}
		}
		
		motor_mode_f( F, F );
    	motor_mode_r( B, F );
		
		motor2_f( 0 ,100 );		
		motor2_r( 0 , 50 );
		
		break;
	
	case 116://////////////////////////////////////////////////////////////////////////
        	/* 右カーブ進入ヨーレート操作 *////////////////////////////////////////////
			///////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( iAngle >= 5 ){
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		if( R == 450 ){
			
			switch( iAngle ){
				case 0:
					servoPwmOut( -100 );
				case 1:	
					servoPwmOut( -80 );
					break;
				case 2:
					servoPwmOut( -80 );
					break;
				case 3:
					servoPwmOut( -60 );
					break;
				case 4:
					servoPwmOut( -50 );
					break;
				default:
					servoPwmOut( -100 );
					break;
			}
						
		}else{
			
			switch( iAngle ){
				case 0:
					servoPwmOut( -50 );
				case 1:	
					servoPwmOut( -30 );
					break;
				case 2:
					servoPwmOut( -20 );
					break;
				case 3:
					servoPwmOut( -20 );
					break;
				case 4:
					servoPwmOut( -10 );
					break;
				default:
					servoPwmOut( -50 );
					break;				
			}
		}
		
		motor_mode_f( F, F );
    	motor_mode_r( F, B );
		
		motor2_f( 100 ,0 );		
		motor2_r( 50 , 0 );
		
		break;
	
	case 121://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入速度による処理の分岐　（左カーブ） *//////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
			
		break;
	
	case 122://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　前輪フルブレーキ（重心移動） *//////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 1;	
		
		if( R1_get() && !sl_up && !sl_bt ){
			pattern = 14;
			break;
		}
		
		if( lEncoderTotal-lEncoderLine >= 100 ) {
            pattern = 123;
			break;
		}
		
		if( iAD_L <= 0  /*&& iAngle <= 5*/  ){
			servoPwmOut( 100 );					// 60
		}else{
			//servoPwmOut( iServoPwm );
			servoPwmOut( 100 );	
		}
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );		

		motor2_f( -100 ,-100 );									
		motor2_r( -80 ,-80 * str_per() /100 );
			 			
		break;
		
	case 123://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　後輪がカーブに入るまで *////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( lEncoderTotal-lEncoderLine >= 200 ){
			
			cnt1 = 0;
			cnt_c = 0;
            pattern = 124;
			break;
		}
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );

		motor2_f( -100, 20 );									
		motor2_r( -80 ,-80 * str_per() / 100 );
			 			
		break;
	
	case 124://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　カーブ初期ブレーキ *////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 0;
		
		//if( R1_get() && !sl_up && !sl_bt ){
		if( (( AD_R1 >> 2 ) <= data_buff[DF_Cin_Sens]) && !sl_up && !sl_bt ){		//20221223
			
			cnt_c = 0;
			pattern = 137;
			break;
		}
/*		
		if( cnt_c >= 50 && iAngle <= -1 ){
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 126;
			break;
		}
*/		
		if( R == 600 && i >= -60 && iEncoder <= 47 ){				//20200105 停止
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 126;
			break;
		}
		
		if( R == 600 ){
			if( iEncoder <= 49 ) {
		
				if( cnt1 >= 3 ){
					pattern = 125;
		           	break;
				}
			
	       	}else{
				cnt1 = 0;
			
	       	}
		}
		
		if( R == 450 ){
			if( iEncoder <= 49 ) {
		
				if( cnt1 >= 3 ){
					pattern = 125;
		           	break;
				}
			
	       	}else{
				cnt1 = 0;
			
	       	}
		}
		
		if( i > -5 && i < 5 ) {
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( B, F );
		
		motor2_f(   0 ,  30/*40*/ );
		//motor2_r( -30 , -30 );									
		motor2_r( -50 , /*-20*/-50 * str_per() / 100 );
			 			
		break;

	case 125://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　カーブ初期ブレーキ *////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 0;
		
		//if( R1_get() && !sl_up && !sl_bt ){
		if( (( AD_R1 >> 2 ) <= data_buff[DF_Cin_Sens]) && !sl_up && !sl_bt ){		//20221223
			
			cnt_c = 0;
			pattern = 137;
			break;
		}
		
		if( cnt_c >= 80 && iAngle <= -8 ){
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 126;
			break;
		}
		
		if( R == 600 && i >= -60 && iEncoder <= 47 ){				// 20200105 停止
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 126;
			break;
		}

		
		if( (i <= -30) && (iAngle <= 0) /*iEncoder <= 43*/ ) {										// 20210131 45	20250405改変
		
			if( cnt1 >= 11 ){
				cnt1 = 0;
				cnt_c = 0;
				lEncoderLine = lEncoderTotal;
				pattern = /*12*/126;
	           	break;
			}
			
       	}else{
			cnt1 = 0;
			
       	}
		
		if( i > -5 && i < 5 ) {
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( B, F );
		
		motor2_f( 0 , /*30*/40 );									
		motor2_r( /*0*/40 * str_per() / 100 , /*30*/40 );
			 			
		break;
	
	case 126://////////////////////////////////////////////////////////////////////////////
		/* タイヤをロックさせないブレーキ（左カーブ） *////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		
		b = sensor_inp(MASK00110);
		if( b == 0x02 || b == 0x06 ){ 
			cnt1 = 0;
			pattern = 14;
			break;
		}
		
		if( iAngle <= -8 ){
			cnt1 = 0;
			cnt_cc = 20;
			c_accel = 1;
			pattern = 12;
			break;
		}
		
		if( i > -5 ) {
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		/*if( iEncoder <=40 && i >= -60 ){
			cnt1 = 0;
			cnt_cc = 0;
			pattern = 12;
			break;
		}*/
		
		if( lEncoderTotal-lEncoderLine >= 150 ) {
			
				if( i < 0 ) {	
					cnt_cc = 20;
					c_accel = 1;							/* 左カーブ処理へ */
            		pattern = 12;
            		cnt1 = 0;
					break;
				
        		} else if( i > 0 ) {							/* 右カーブ処理へ */
            		cnt_cc = 0;
					pattern = 15;
            		cnt1 = 0;
					break;
        		}
        }
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( B, F );		
		
		motor2_f( diff_fi( 50 ), 50 );								
		motor2_r( /*diff_ri( 30 )*/diff_ri(50) * str_per() / 100, /*50*/diff_ro(50) );
		
		break;
	
	case 127://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　S字切返し 右→左 *//////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( iAngle > 10 || iServoPwm < 0 ){
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		if( iEncoder <= 52 ){
			if( cnt_c >= 11 ){					//20221223
				pattern = 17;
				break;
			}
		}else{
			cnt_c = 0;
		}
		
		//servoPwmOut( iServoPwm );
		//servoPwmOut( 100 );
		
		if( i > 0 ){
			
			servoPwmOut( 50 );					//20221224
			
			motor_mode_f( B, F );				//20221223
	    	motor_mode_r( F, F );
		
			motor2_f( 0 , 0 );									
			motor2_r( 0 , 0 );
		
		}else{
			
			servoPwmOut( iServoPwm );			//20221224
			
			motor_mode_f( F, F );
	    	motor_mode_r( F, F );
		
			motor2_f( 0 , 50 );									
			motor2_r( 0 , 0 );
		
		}	
			 			
		break;
	
	case 128:///////////////////////////////////////////////////////////////////////////////
		/* 低速カーブ進入処理（左カーブ） */////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		if( R1_get() && !sl_up ){
			
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				DG_sup = 0;
				pattern = 14;
				break;
			}
		}else{
			cnt_dgsens = 0;
		}
		
		if( iAngle < 0 && i > -70 || i < -50 ) {
			
			if( cnt1 >= 5 ){
            	cnt1 = 100;
				cnt_cc = 0;
				pattern = 12;
	           	break;
			}
       	}else{
			cnt1 = 0;
       	}
/*		
		if( iAngle < 0 && i > -70 ){
			
			if( cnt_CCont >= 70 ){
				cnt_cc = 0;
				pattern = 12;
	           	break;
			}
		}else{
			cnt_CCont = 0;
		}
*/		
		if( iAngle > iAngle_max ){
			iAngle_max = iAngle;
		}
		
		if( cnt_Cin >= 5 ){
			
			cnt_Cin = 0;
		
			CinPower_Now = ( iAngle_max - iAngle ) * 10;
			
			if( CinPower_Now >= CinPower_max ){
				CinPower_max = CinPower_Now;
			}
			CinPower = CinPower_max;
			
			if( CinPower >= 100 ) CinPower = 100;
			if( CinPower <=   0 ) CinPower =   0;
		}
	
		servoPwmOut( iServoPwm );
		
		if( i < -95 ){
			motor_mode_f( F, F );
		   	motor_mode_r( B, F );
		
			motor2_f( 0 , 30 );									
			motor2_r( 0 , 30 );
				
		}else{				
			motor_mode_f( F, F );
		    motor_mode_r( B, F );
			
			if( iEncoder >= 45 ){
				//motor2_f( 0, CinPower >> 1 );									
				//motor2_r( 0, CinPower );
				motor2_f( 0, CinPower >> 1 );									
				motor2_r( 0, 100 );
					
			}else{
				motor2_f( 0, CinPower >> 1 );									
				motor2_r( 0, 100 );
			}
			
		}			 	
		break;
	
	case 129:///////////////////////////////////////////////////////////////////////////////
		/* アンダーステア回復処理 */////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 2;
		
		if( cnt1 <= 60 ){
			st_mode = 0;
			cnt_st = 0;
			r_tako = 0;
			iAngle_max = 0;
			CinPower_max = 0;
			cnt_CCont = 0;
			pattern = 128;
			break;
		}
		
		if( R1_get() && !sl_up ){
			
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				DG_sup = 0;
				pattern = 14;
				break;
			}
		}else{
			cnt_dgsens = 0;
		}
		
		if( iAngle > iAngle_max ){
			iAngle_max = iAngle;
		}
		
		CinPower = ( iAngle_max - iAngle ) * 10;
		if( CinPower >= 100 ) CinPower = 100;
		if( CinPower <=   0 ) CinPower =   0;
		
		if( iAngle < 0 ) {
			pattern = 12;
	       	break;
       	}
	
		servoPwmOut( iServoPwm );
		
		if( i < -95 ){
			motor_mode_f( F, F );
		   	motor_mode_r( B, F );
		
			motor2_f( diff_fi( 30 ) , 30 );									
			motor2_r( 0 , 30 );
				
		}else{				
			motor_mode_f( F, F );
		    motor_mode_r( B, F );
			
			if( iEncoder >= 43 ){
				motor2_f( diff_fi( 50 ), 50 );									
				motor2_r( 0, 0 );
					
			}else{
				motor2_f( diff_fi( CinPower ), CinPower );									
				motor2_r( 0, CinPower );
			}
			
		}			 	
		break;
	
	case 130:///////////////////////////////////////////////////////////////////////////////
		/* アンダーステア回復処理 */////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 2;
		
		break;
	
	case 131://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入速度による処理の分岐（右カーブ）*/////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		 
		break;
	
	case 132://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　前輪フルブレーキ（重心移動）*///////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( L1_get() && !sl_up && !sl_bt ){
			pattern = 17;
			break;
		}
		
		if( lEncoderTotal-lEncoderLine >= 100 ) {
            pattern = 133;
			break;
		}
				
		if( iAD_R <= 0 /*&& iAngle <= 5*/ ){		//5
			servoPwmOut( -100 );				//-100
		}else{
			servoPwmOut( iServoPwm );
			//servoPwmOut( -100 );	
		}
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor2_f( -100, -100 );									
		motor2_r( -80 * str_per() / 100 ,-80 );
			 	
		break;	
		
	case 133://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　後輪がカーブに入るまで *////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 1;
		
		if( lEncoderTotal-lEncoderLine >= 200 ){
			
			cnt1 = 0;
			cnt_c = 0;
            pattern = 134;
			break;
		}
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor2_f( 20, -100 );						
		motor2_r( -80 * str_per() / 100 ,-80 );
			 	
		break;
	
	case 134://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　カーブ初期ブレーキ *////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 0;
		
		//if( L1_get() && !sl_up && !sl_bt ){
		if( (( AD_L1 >> 2 ) <= data_buff[DF_Cin_Sens]) && !sl_up && !sl_bt ){		//20221223
			
			cnt_c = 0;			
			pattern = 127;
			break;
		}
/*		
		if( cnt_c >= 50 && iAngle <= -1 ){
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 136;
			break;
		}
*/	
		if( R == 600 && i <= 60 && iEncoder <= 47 ){				// 20200105 停止
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 136;
		}

	
		if( iEncoder <= 49 ) {							//20181003
		
			if( cnt1 >= 3 ){
				pattern = 135;
	           	break;
			}
			
       	}else{
			cnt1 = 0;
			
       	}
		
		if( i > -5 && i < 5 ) {
			cnt1 = 0;
			pattern = 11;
			break;
		}
	
		servoPwmOut( iServoPwm );
			
		motor_mode_f( F, F );
    	motor_mode_r( F, B );
		
		motor2_f(  /*30*/40 ,   0 );						
		//motor2_r( -30 , -30 );
		motor2_r( /*-20*/ -50 * str_per() / 100 , -50 );
			 	
		break;	
	
	case 135://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　カーブ初期ブレーキ *////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 0;
		
		//if( L1_get() && !sl_up && !sl_bt ){
		if( (( AD_L1 >> 2 ) <= data_buff[DF_Cin_Sens]) && !sl_up && !sl_bt ){		//20221223
			
			cnt_c = 0;			
			pattern = 127;
			break;
		}
		
		if( cnt_c >= 80 && iAngle <= -8 ){
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 136;
			break;
		}
		
		if( R == 600 && i <= 60 && iEncoder <= 47 ){				// 20200105 停止
			cnt1 = 0;
			cnt_c = 0;
			lEncoderLine = lEncoderTotal;
			pattern = 136;
			break;
		}
		
		if( (i >= 30) && (iAngle <= 0) /*iEncoder <= 45*/  ) {							//20181003	20250808改変
		
			if( cnt1 >= 11 ){
            	cnt1 = 0;
				cnt_c = 0;
				lEncoderLine = lEncoderTotal;
				pattern = 136/*15*/;
	           	break;
			}
			
       	}else{
			cnt1 = 0;
			
       	}
		
		if( i > -5 && i < 5 ) {
			cnt1 = 0;
			pattern = 11;
			break;
		}
	
		servoPwmOut( iServoPwm );
			
		motor_mode_f( F, F );
    	motor_mode_r( F, B );
			
		motor2_f( /*30*/40 , 0 );						
		motor2_r( /*30*/60 , /*0*/40 * str_per() / 100 );
			 	
		break;	

	case 136://////////////////////////////////////////////////////////////////////////////
		/* タイヤをロックさせないブレーキ（右カーブ） *////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		
		b = sensor_inp(MASK01100);	
		if( b == 0x08 || b == 0x0c || AD_L1 < 200) {	/*20241220追加*/
			cnt1 = 0;
			pattern = 17;
			break;
		}
		
		if( iAngle <= -8 ){
			cnt1 = 0;
			cnt_cc = 20;
			c_accel = 1;
			pattern = 15;
			break;
		}
				
		if( i < 5 ) {
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		/*if( iEncoder <=40 && i <= 60 ){
			cnt1 = 0;
			cnt_cc = 0;
			pattern = 15;
			break;
		}*/
		
		if( lEncoderTotal-lEncoderLine >= 150 ) {
				
				if( i < 0 ) {
					cnt_cc = 20;
					c_accel = 1;								/* 左カーブ処理へ */
            		pattern = 12;
            		cnt1 = 0;
					break;
				
        		} else if( i > 0 ) {							/* 右カーブ処理へ */
            		cnt_cc = 20;
					c_accel = 1;
					pattern = 15;
            		cnt1 = 0;
					break;
        		}
        }
	
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, B );
		
		motor2_f( 50 , diff_fi( 50 ) );						
		motor2_r( /*50*/diff_ro(50) , /*diff_ri( 30 )*/diff_ri(50)*str_per() / 100 );
		
		break;	
	
	case 137://////////////////////////////////////////////////////////////////////////////
		/* カーブ進入ブレーキ　S字切返し 左→右 *//////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 1;
				
		if( iAngle > 10 || iServoPwm > 0 ){
			cnt1 = 0;
			pattern = 11;
			break;
		}
		
		if( iEncoder <= 52 ){
			if( cnt_c >= 11 ){					//20221223
				pattern = 14;
				break;
			}
		}else{
			cnt_c = 0;
		}
	
		//servoPwmOut( iServoPwm );
		//servoPwmOut( -100 );						//20221224
		
		if( i < 0 ){
			
			servoPwmOut( -50 );					//20221224
				
			motor_mode_f( F, B );				//20221223
	    	motor_mode_r( F, F );
			
			motor2_f( 0 , 0 );						
			motor2_r( 0 , 0 );
			
		}else{
			
			servoPwmOut( iServoPwm );			//20221224
			
			motor_mode_f( F, F );
	    	motor_mode_r( F, F );
			
			motor2_f( 50 , 0 );						
			motor2_r( 0 , 0 );
		
		}				
			 	
		break;	
		
	case 138://////////////////////////////////////////////////////////////////////////////
		/* タイヤをロックさせないブレーキ（右カーブ） *////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		if( L1_get() && !sl_up ){
			
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				DG_sup = 0;
				pattern = 17;
				break;
			}
		}else{
			cnt_dgsens = 0;
		}
		
		if( iAngle <= 0 && i < 70 || i > 50 ) {
			
			if( cnt1 >= 5 ){
            	cnt1 = 100;
				cnt_cc = 0;
				pattern = 15;
	           	break;
			}
       	}else{
			cnt1 = 0;
       	}
/*		
		if( cnt_CCont >= 70 ){
			
			if( iAngle <= 0 && i < 70 ){
				cnt_cc = 0;
				pattern = 15;
	           	break;
				
			}else{				
			cnt_CCont = 0;
			}
		}
*/		
		if( iAngle > iAngle_max ){
			iAngle_max = iAngle;
		}
		
		if( cnt_Cin >= 5 ){
			
			cnt_Cin = 0;
		
			CinPower_Now = ( iAngle_max - iAngle ) * 10;
			
			if( CinPower_Now >= CinPower_max ){
				CinPower_max = CinPower_Now;
			}
			CinPower = CinPower_max;
			
			if( CinPower >= 100 ) CinPower = 100;
			if( CinPower <=   0 ) CinPower =   0;
		}
	
		servoPwmOut( iServoPwm );
		
		if( i > 95 ){
			motor_mode_f( F, F );
		    motor_mode_r( F, B );
			
			motor2_f( 30 , 0 );						
			motor2_r( 30 , 0 );
				
		}else{
			motor_mode_f( F, F );
		   	motor_mode_r( F, B );
				
			if( iEncoder >= 45 ){
				motor2_f( CinPower >> 1, 0 );									
				motor2_r( 100 ,0 );
			}else{
				motor2_f( CinPower >> 1, 0 );									
				motor2_r( 100 ,0 );
			}

		
		}	
		break;
	
	case 139://////////////////////////////////////////////////////////////////////////////
		/* アンダーステア回復処理 *////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 2;
		
		if( cnt1 <= 60 ){
			st_mode = 0;
			cnt_st = 0;
			l_tako = 0;
			iAngle_max = 0;
			CinPower_max = 0;
			cnt_CCont = 0;
			pattern = 138;
			break;
		}
		
		if( L1_get() && !sl_up ){
			
			cnt_dgsens++;
			
			if( cnt_dgsens >= 2 ){
				cnt_dgsens = 0;
				DG_sup = 0;
				pattern = 17;
				break;
			}
		}else{
			cnt_dgsens = 0;
		}
		
		if( iAngle > iAngle_max ){
			iAngle_max = iAngle;
		}
		
		CinPower = ( iAngle_max - iAngle ) * 10;
		if( CinPower >= 100 ) CinPower = 100;
		if( CinPower <=   0 ) CinPower =   0;
		
		if( iAngle < 0 ) {
			pattern = 15;
	        break;
       	}
	
		servoPwmOut( iServoPwm );
		
		if( i > 95 ){
			motor_mode_f( F, F );
		    motor_mode_r( F, B );
			
			motor2_f( 30 , diff_fi( 30 ) );						
			motor2_r( 30 , 0 );
				
		}else{
			motor_mode_f( F, F );
		   	motor_mode_r( F, B );
			
			if( iEncoder >= 43 ){
				motor2_f( 50, diff_fi( 50 ) );									
				motor2_r( 0 ,0 );
			}else{
				motor2_f( CinPower, diff_fi( CinPower ) );									
				motor2_r( CinPower ,0 );
			}

		
		}	
		break;
	
	case 140://////////////////////////////////////////////////////////////////////////////
		/* アンダーステア回復処理 *////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		Trace_Gain  = 2;
		
		break;
	
	case 151:///////////////////////////////////////////////////////////////////////////////
		/* アンダーステアブレーキ */////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		
		if( iEncoder <= 41) {
		
			if( cnt1 >= 5 ){
            	cnt1 = 0;
				cnt_cc = 0;
				pattern = 12;
            	break;
			}
        }else{
			cnt1 = 0;
        }
	
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, B );
    	motor_mode_r( B, B );
		
		motor2_f( diff_fi(60), 60 );									
		motor2_r( 0, diff_ro(30) );
			 	
		break;
	
	case 152://////////////////////////////////////////////////////////////////////////////
		/* アンダーステアブレーキ *////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 1;
		
		if( iEncoder <= 41 ) {
			
			if( cnt1 >= 5 ){
				cnt1 = 0;
				cnt_cc = 0;
				pattern = 15;
            	break;
			}
        }else{
			cnt1 = 0;
        }
	
		servoPwmOut( iServoPwm );
			
		//motor_mode_f( B, F );
    	//motor_mode_r( B, B );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		//motor2_f( 60, diff_fi(60) );									
		//motor2_r( diff_ro(30) ,0 );
		
		motor2_f( 30 ,0/*diff_fi(60)*/ );					
		motor2_r( 0 ,diff_ri(20) );
			 	
		break;
							
	case 161://////////////////////////////////////////////////////////////////////////////
		/* 坂道センサが反応した時の走行　上り反応マックスまでのブレーキ *//////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 1;
		
		r_tako = 0;
		l_tako = 0;
		
		if( LC_No_Sub != LC_No ){
			LC_No_Sub = LC_No;
		} 
  		
		//pattern = 163;
		//break;
		
		BarPitch = getBarPitch();
		
		if( BarPitch > BarPitch_Max ){
			BarPitch_Max = 	BarPitch;
		}	
		
		if( BarPitch <= ( BarPitch_Max - 5 ) ) {
            pattern = 162;
			break;
        }
/*		
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 4;
			if( iSetPwm <= -30 ){
				iSetPwm =  -30;
			}
			if( iSetPwm >= 30 ){
				iSetPwm =  30;
			}										//20160312 岡谷講習会
			servoPwmOut( iSetPwm );
			
		}else{
			
			if( iServoPwm >= 30 ){
				iServoPwm = 30;
			}
			
			if( iServoPwm <= -30 ){
				iServoPwm = -30;
			}										//20160312 岡谷講習会
			
			servoPwmOut( iServoPwm );
		
		}
*/
		//Slope_Handle();
		
		if( !sensor_inp(MASK11111) ) {
			
			servoPwmOut( iServoPwm/* << 4*/ );
			
		}else if( i <= -10 || i >= 10 ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			servoPwmOut( iServoPwm / 4 );
		
		}
			
		if( iEncoder <= 63 ) {
		
			motor_mode_f( F, F );
    		motor_mode_r( F, F );
				
			motor3_f( data_buff[DF_CNT_s] ,100 ,100 );
			motor3_r( data_buff[DF_CNT_s] ,100 ,100 );
	
		}else{
			
			motor_mode_f( B, B );
    		motor_mode_r( B, B );
		
			motor2_f(-100, -100 );
			motor2_r( -50 ,-50 );
			
			//motor_mode_f( F, F );
    		//motor_mode_r( F, F );
				
			//motor3_f( data_buff[DF_CNT_s] ,100 ,100 );
			//motor3_r( data_buff[DF_CNT_s] ,100 ,100 );
			
		}
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
			break;
		}									/* １周走行したら停止 */
		
  		break;
	
	case 162://////////////////////////////////////////////////////////////////////////////
		/* 坂道センサが反応した時の走行　上り反応なくなるまで *////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		if( slope_get != 1 && sensor_inp(MASK11111) ){
			
			Slope_bar_up = 0;		
            pattern = 163;
			break;
		}
		
		//Slope_Handle();
		
		if( !sensor_inp(MASK11111) ) {
			
			servoPwmOut( iServoPwm/* << 4*/ );
			
		}else if( i <= -10 || i >= 10 ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			servoPwmOut( iServoPwm / 4 );
		
		}
		
		motor_mode_f( B, B );
    	motor_mode_r( F, F );
		
		motor2_f( 100 ,100 );
		motor2_r( 0 ,0 );
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
			break;
		}									/* １周走行したら停止 */
		
  		break;
	
	case 163://////////////////////////////////////////////////////////////////////////////
		/* 坂道センサが反応した時の走行　上り坂全開 *//////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
#if 0		
		/* 誤検出対策 */
		
		if( i > 50 ) {
			//s_in = iEncoder;
			slope_run = 0;
            pattern = 11;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -50 ) {
			//s_in = iEncoder;
			slope_run = 0;
            pattern = 11;
			cnt1 = 0;
			break;
		}
#endif		
		if( lEncoderTotal-lEncoderSL <= 1500 ){
			//s_in = iEncoder;
			slope_run = 0;
            pattern = 11;
			cnt1 = 0;
			break;
		}
		
		if( lEncoderTotal-lEncoderLine >= (int)data_buff[DF_SL_up_L] * 10 ) {    	
														/* 上り坂長さ	10°	750			*/
														/*				７°	1200		*/
			
			lEncoderLine = lEncoderTotal;
			iSensorPattern = 0;
			DG_sup = 0;
			slope_run = 0;
            pattern = 164;
			break;
        }
		
		//Slope_Handle();
		servoPwmOut( iServoPwm / 2 );
			
			motor_mode_f( F, F );
    		motor_mode_r( F, F );
				
			motor3_f( data_buff[DF_CNT_SL_UP] ,100 ,100 );
			motor3_r( data_buff[DF_CNT_SL_UP], 100, 100 );
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
			break;
		}									/* １周走行したら停止 */
		
  		break;
	
	case 164://////////////////////////////////////////////////////////////////////////////
		/* 坂道頂上付近の走行 *////////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 0;
		
		b = getBarPitch();
		
		if( slope_get == -1 || ( b >= -5 && b <= 5 && !sensor_inp(MASK11111) ) ){
			lEncoderLine = lEncoderTotal;
			pattern = 165;
            break;
		}
#if 0				
		/* 誤検出対策 */
		
		if( i > 55 ) {
			//s_in = iEncoder;
			DG_sup = 1;
            pattern = 11;
			cnt1 = 0;
			break;
        } 
  
  		if( i < -55 ) {
			//s_in = iEncoder;
			DG_sup = 1;
            pattern = 11;
			cnt1 = 0;
			break;
		}
#endif		
		if( lEncoderTotal-lEncoderLine >= 3000 ) {
			//s_in = iEncoder;
			DG_sup = 1;
            pattern = 11;
            cnt1 = 0;
			break;
        }
  
  		Slope_Handle();
		//servoPwmOut( iServoPwm / 2 );
		
		if( iEncoder <= ( /*36*/data_buff[DF_CNT_SL_TOP] + 3 ) ) {		/* スピードによる処理の分岐 */
		
			motor_mode_f( F, F );
    		motor_mode_r( F, F );
				
			//motor3_f( data_buff[DF_CNT_SL_TOP] ,100 ,100 );
			//motor3_r( data_buff[DF_CNT_SL_TOP] ,80 ,80 );
			motor3_f( data_buff[DF_CNT_SL_TOP] ,0 ,0 );
			motor3_r( data_buff[DF_CNT_SL_TOP] ,50 ,50 );
	
		}else{
			
			motor_mode_f( B, B );
    		motor_mode_r( B, B );
		
			motor2_f( -100, -100 );
			motor2_r( -10 ,-10 );
			
		}
		
  		break;
	
	case 165://///////////////////////////////////////////////////////////////////////////
		/* 坂道頂上の処理（バーが安定するまで待つ） */////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		DG_sup = 0;
		
		if( slope_get == -1) {
			
			lEncoderLine = lEncoderTotal;				
            pattern = 166;
			break;
        }
  
  		Slope_Handle();
		//servoPwmOut( iServoPwm / 2 );
/*
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 4;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );	
			
		}else{
			
			servoPwmOut( iServoPwm / 2 );
		
		}
*/		
		if( iEncoder <= ( data_buff[DF_CNT_SL_TOP] ) ) {		/* スピードによる処理の分岐 */
		
			motor_mode_f( F, F );
    		motor_mode_r( F, F );
				
			//motor3_f( data_buff[DF_CNT_SL_TOP] ,100 ,100 );
			//motor3_r( data_buff[DF_CNT_SL_TOP] ,80 ,80 );
			motor3_f( data_buff[DF_CNT_SL_TOP] ,0 ,0 );
			motor3_r( data_buff[DF_CNT_SL_TOP] ,50 ,50 );
	
		}else{
			
			motor_mode_f( B, B );
    		motor_mode_r( B, B );
		
			motor2_f( -100, -100 );
			motor2_r( -10 ,-10 );
			
		}
		
		break;
		
	case 166://///////////////////////////////////////////////////////////////////////////
		/* 坂道頂上の処理（バーが安定するまで待つ） */////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
	
		DG_sup = 0;
		
		Trace_Gain  = 1;
				
		if( lEncoderTotal-lEncoderLine >= 150 ) {
			
			pattern = 167;
			break;
        }
  
  		Slope_Handle();
		/*
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 4;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );	
			
		}else{
			
			servoPwmOut( iServoPwm / 2 );
		
		}*/
		
		//servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( B, B );
		
		motor2_f( 0 , 0 );
		motor2_r( -10 , -10 );
		//motor6_r( data_buff[DF_CNT_SL_TOP] ,80 ,80 );
		
		//Basic_run_power( i );
		
		break;
		
	case 167://///////////////////////////////////////////////////////////////////////////
		/* 坂道頂上の処理 *///////////////////////////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 1;	
				
		if( slope_get != -1 ){
			lEncoderLine = lEncoderTotal;
			pattern = 168;
			break;
		}
		
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 8;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );	
			
		}else{
			
			servoPwmOut( iServoPwm );
		
		}
		
		motor_mode_f( F, F );
		motor_mode_r( B, B );
		
		if( i <= -10 ){
		
			//motor2_f( diff_fi(80), 80 );
			motor2_f( 0, 0 );
			motor2_r( diff_ri( 0 ), 0 );
		
		}else if( i >= 10 ){
		
			//motor2_f( 80, diff_fi(80) );
			motor2_f( 0, 0 );
			motor2_r( 0, diff_ri( 0 ) );
		
		}else{
				
			motor3_f( data_buff[DF_CNT_s] ,100 ,100 );
			motor2_r( 0, 0 );
		}
		
		//Basic_run_power( i );
		
		break;
		
	case 168:///////////////////////////////////////////////////////////////////////////////
		/* 坂道頂上超え *///////////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 1;	
		
		if( lEncoderTotal-lEncoderLine >= 450 ) {
			
			sl_up = 1;
			cnt_sl_st = 1;				// 坂上に曲線がある場合
			//cnt_sl_st = 2;				// 坂上が直線のみの場合
			
			pattern = 11;
            cnt1 = 0;
			break;
        }
  
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 8;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );	
			
		}else{
			
			servoPwmOut( iServoPwm );
		
		}
		Basic_run_power( i );
		
		break;
	
	case 171://///////////////////////////////////////////////////////////////////////////
		/* 下り坂道センサが反応した時の走行　坂道センサ再確認 *///////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 1;
		
		r_tako = 0;
		l_tako = 0;
		sl_up = 0;
		
		if( LC_No_Sub != LC_No ){
			LC_No_Sub = LC_No;
		} 
	
		data_buff[DF_CNT_SL_ST2] = Down_SP - 5;
		lEncoderLine = lEncoderTotal;
		DG_sup = 0;
		pattern = 172;
        cnt1 = 0;
		break;
	
	case 172://///////////////////////////////////////////////////////////////////////////
		/* 下り坂道センサが反応した時の走行　タイヤが坂の上にある *///////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		DG_sup = 0;
		
		if( !sensor_inp(MASK11111) ) {
				iSensorPattern = 0;
		}
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}									/* １周走行したら停止 */
		
		if( lEncoderTotal-lEncoderLine >= 120 ) {
            pattern = 173;
			break;
        }
  		
		Slope_Handle();
		/*
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 2;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm );
		
		}
		*/
		
		motor_mode_f( F, F );
	    motor_mode_r( B, B );
		
		motor3_f( data_buff[DF_CNT_SL_ST2], 0 , 0 );		
		motor6_r( data_buff[DF_CNT_SL_ST2], 0,  0 );
  
  		break;
	
	case 173://///////////////////////////////////////////////////////////////////////////
		/* 下り坂道センサが反応した時の走行　センサバーが水平に戻るのを待つ */////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		DG_sup = 0;
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}									/* １周走行したら停止 */
		
		if( getBarPitch() >= 3 ){
			lEncoderLine = lEncoderTotal;
			lEncoderSL = lEncoderTotal;
			pattern = 174;
			break;
		}
		
		Slope_Handle();
		/*
		if( !sensor_inp(MASK11111) ) {
			
			iSetPwm = iServoPwm * 2;
			if( iSetPwm <= -100 ){
				iSetPwm =  -100;
			}
			if( iSetPwm >= 100 ){
				iSetPwm =  100;
			}
			servoPwmOut( iSetPwm );
			
		}else{
			
			servoPwmOut( iServoPwm / 2 );
		
		}
		*/
		
		motor_mode_f( F, F );
	    motor_mode_r( B, B );
		
		motor3_f( data_buff[DF_CNT_SL_ST2], 0,  0 );	
		motor6_r( data_buff[DF_CNT_SL_ST2], 0,  0 );
				
  		break;
	
	case 174://///////////////////////////////////////////////////////////////////////////
		/* 前輪の着地処理 *///////////////////////////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 0;
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}									/* １周走行したら停止 */
		
		if( getBarPitch() <= 0 ){
			SL_Curve = 0;
            pattern = 175;
			break;
        }
  
		if( lEncoderTotal-lEncoderLine >= 500 ) {
			SL_Curve = 0;
            pattern = 175;
			break;
        }
  
		servoPwmOut( 0 );
					
		motor_mode_f( F, F );
		motor_mode_r( F, F );
		
		motor2_f( 100 , 100 );		
		motor2_r( 0 , 0 );
		
  		break;
	
	case 175:///////////////////////////////////////////////////////////////////////////////
		/* 後輪の着地処理 */////////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 0;
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}									/* １周走行したら停止 */
				
		 if( getBarPitch() >= 1 ){
            pattern = 176;
			break;
        }
  
  		//servoPwmOut( iServoPwm );
		Slope_Handle();
			
		motor_mode_f( F, F );
		motor_mode_r( B, B );
		
		motor2_f( 100 , 100 );		
		motor2_r( 30 , 30 );
  
  		break;
	
	case 176:///////////////////////////////////////////////////////////////////////////////
		/* ピッチ角安定待ち *///////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 0;
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}									/* １周走行したら停止 */
				
		 
		if( lEncoderTotal-lEncoderLine >= (int)data_buff[DF_SL_dn_L] * 10 ) {
			//DG_sup = 0;
            pattern = 177;
			break;
        }
  
  		//servoPwmOut( iServoPwm );
		Slope_Handle();
			
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
				
		motor3_f( data_buff[DF_CNT_SL_DN] ,100 ,100 );
		motor3_r( data_buff[DF_CNT_SL_DN], 100, 100 );
  
  		break;
			
	case 177:///////////////////////////////////////////////////////////////////////////////
		/* 下り全開　坂下検出 */////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		DG_sup = 0;
		
		if( lEncoderTotal >= EncStop ){
			pattern = 200;
		}									/* １周走行したら停止 */
				
		 
		if( slope_get == 1 ){									/* 坂道アナログセンサによる下り終わり検出 */
			BarPitch_Max = 0;
			Slope_bar_up = 1;
			
			DsensUp3Hi_Set();
			
			lEncoderLine = lEncoderTotal;
			cnt1 = 0;
			pattern = 178;
            break;
		}
		
		Slope_Handle();
		
		motor_mode_f( B, B );
		motor_mode_r( B, B );
		
		motor6_f( data_buff[DF_CNT_SL_BOT], 100 , 100 );		
		motor6_r( data_buff[DF_CNT_SL_BOT], 100 , 100 );		
  
  		break;
		
	case 178://////////////////////////////////////////////////////////////////////////////
		/* バーが安定するまで待つ *////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 0;
		DG_sup = 1;
		
		BarPitch = getBarPitch();
		
		if( BarPitch > BarPitch_Max ){
			BarPitch_Max = 	BarPitch;
		}	
		
		if( ( BarPitch <= ( BarPitch_Max - /*40*/30 ) ) && cnt1 >= 40 ) {	//リフレクター距離確認
			lEncoderSL_BT = lEncoderTotal;
            pattern = 179;
			break;
        }
		
		if( !sensor_inp(MASK11111) ) {
			
			servoPwmOut( iServoPwm/* << 4*/ );
			
		}else if( ( i <= -10 || i >= 10 ) || !C_get() ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			servoPwmOut( iServoPwm / 4 );
		
		}
			
		motor_mode_f( B, B );
	    motor_mode_r( B, B );
			
		switch( data_buff[DF_SL_BT_Brake] ){
			case 0:
				motor2_f( 100 ,100 );		
				motor2_r( 100 ,100 );
				break;
					
			case 1:
				motor2_f(  -50 , -50 );		
				motor2_r(    0 ,   0 );
				break;
					
			case 2:
				motor2_f( -50 , -50 );		
				motor2_r(   0 ,   0 );
				break;
				
			default:
				break;
		}
		  
  		break;
		
	case 179://///////////////////////////////////////////////////////////////////////////////
		/* ピッチ角が安定するまで待つ *///////////////////////////////////////////////////////
		//////////////////////////////////////////////////////////////////////////////////////
	
		check_line  = 1;
		check_slope = 0;
		
		BarPitch = getBarPitch();
		
		if( BarPitch > BarPitch_Max ){
			BarPitch_Max = 	BarPitch;
			pattern = 178;
			break;
		}	
		
		if( slope_get != 1 ){						/* 坂道アナログセンサによる下り終わり検出 */
		
			sl_bt = 1;
			DG_sup = 1;
			Slope_bar_up = 0;
			slope_run = 0;
			cnt_st = 0;
			st_mode = 1;
			lEncoderLine = lEncoderTotal;
			pattern = 180;
			break;
		}
		
		//servoPwmOut( iServoPwm );
		//Slope_Handle();
		
		if( !sensor_inp(MASK11111) ) {
			
			servoPwmOut( iServoPwm/* << 4*/ );
			
		}else if( ( i <= -10 || i >= 10 ) || !C_get() ){
			
			servoPwmOut( iServoPwm );
		
		}else{
			
			servoPwmOut( iServoPwm / 4 );
		
		}
					
		motor_mode_f( B, B );
	    motor_mode_r( B, B );
			
		switch( data_buff[DF_SL_BT_Brake] ){
			case 0:
			case 1:
			//case 2:
				motor6_f( data_buff[DF_CNT_s] ,100 ,100 );			
				motor2_r( 100 ,100 );
				break;
					
			case 2:
				motor6_f( data_buff[DF_CNT_s] ,100 ,100 );		
				motor2_r(  -20 , -20 );
				break;
				
			default:
				break;
		}
		  
  		break;
		
	case 180:////////////////////////////////////////////////////////////////////////////
		/* 坂下右カーブ専用処理　JMCR2022全国 *//////////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 1;
		check_slope = 0;
		Trace_Gain  = 0;

/*
		if( i > 40 ) {
			cnt_cc = 20;
			c_accel = 1;
			pattern = 15;
           	cnt1 = 0;
			break;

		if( ( i < -20 && iAngle >= 5 ) || ( L2_get() )  ) {
			lEncoderLine = lEncoderTotal;
			st_mode = 0;
			cnt_st = 0;
			l_tako = 0;
			pattern = 122;
           	break;		
		}
		
		if( ( i > 20 && iAngle >= 5 ) || ( R2_get() )  ) {
			lEncoderLine = lEncoderTotal;
			st_mode = 0;
			cnt_st = 0;
			l_tako = 0;
			pattern = 132;
           	break;		
		}
*/
		switch( sensor_inp(MASK11111) ){
				
			case 0x00:
				servoPwmOut( iServoPwm );
				break;
				
			case 0x04:
				if( i <= -10 || i >= 10 ){
					servoPwmOut( iServoPwm );
				}else{
					servoPwmOut( iServoPwm/* / 2*/ );
				}
				break;
					
			default:
				servoPwmOut( iServoPwm );
				break;
				
		}
			
		Basic_run_power_SL_BT( i );
		
		if( lEncoderTotal-lEncoderLine >= (int)data_buff[DF_SL_bt_L] * 10 /*300/*2000/*600*/ ) { 
			//st_mode = 1;
			//s_in = iEncoder;
            pattern = 11;
            cnt1 = 200;
			break;
        }
		  
  		break;
	
	case 199:////////////////////////////////////////////////////////////////////////////////
		/* 急停止（デバック用） *////////////////////////////////////////////////////////////
		/////////////////////////////////////////////////////////////////////////////////////
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor6_f( 0, 0 ,0 );
		motor6_r( 0, 0, 0 );
		
		if( iEncoder <= 0 ) {
			cnt1 = 0;
			pattern = 201;
		}
		
		break;
  							
	case 200:///////////////////////////////////////////////////////////////////////////////
		/* 走行終了 *///////////////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		AutoPower = 0;
		pattern = 202;
		
		break;
	
	case 201://////////////////////////////////////////////////////////////////////////////
		/* 走行終了・サーボ停止 *//////////////////////////////////////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		AutoPower = 0;
		servoPwmOut( 0 );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor2_f( 0, 0 );
		motor2_r( 0, 0 );
		
		lcdPosition( 0, 0 );
        lcdPrintf( "EncCnt =%08ld ", lEncoderTotal );
				
		break;
	
	case 202:///////////////////////////////////////////////////////////////////////////////
		/* 走行終了 *///////////////////////////////////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		Trace_Gain  = 0;
		
		servoPwmOut( iServoPwm );
		
		motor_mode_f( F, F );
    	motor_mode_r( F, F );
		
		motor3_f( 0, 0 ,0 );
		motor3_r( 0, 0, 0 );
		
		if( iEncoder <= 0 ) {
			cnt1 = 0;
			pattern = 203;
		}
		
		break;
	
	case 203://////////////////////////////////////////////////////////////////////////////
		/* 走行終了・サーボ停止 エンコーダカウントによる非常停止 */////////////////////////
		///////////////////////////////////////////////////////////////////////////////////
		
		check_line  = 0;
		check_slope = 0;
		
		servoPwmOut( 0 );
		
		motor_mode_f( B, B );
    	motor_mode_r( B, B );
		
		motor2_f( 0, 0 );
		motor2_r( 0, 0 );
		
		//lcdPosition( 0, 0 );
        //lcdPrintf( "ReduceTime =%4d", cnt_Reduce );
		//lcdPosition( 0, 1 );
		//lcdPrintf( "InSP=%2d:OutSP=%2d", ReduceIn_sp, ReduceOut_sp );
				
		break;
		
	case 241:
        /* 停止 */
			lcdPosition( 0, 0 );
        	lcdPrintf( "Data Load mode  " );
			
        	servoPwmOut( 0 );
        	motor2_f( 0, 0 );
        	motor2_r( 0, 0 );
        	setBeepPatternS( 0xc000 );
        	saveFlag = 0;
        	saveSendIndex = 0;
        	pattern = 242;
        	cnt1 = 0;
        	break;

    case 242:
        	/* プッシュスイッチが離されたかチェック */
        	if( !pushsw_get() ) {
         	   pattern = 243;
         	   cnt1 = 0;
        	}
        	break;

   	case 243:
        	/* 0.5s待ち */
        	if( cnt1 >= 500 ) {
            	pattern = 244;
            	cnt1 = 0;
        	}
        	break;

    case 244:
        	/* プッシュスイッチが押されたかチェック */
        	//led_out( cnt1 / 200 % 2 ? 0x6 : 0x9  );
        	if( pushsw_get() ) {
				lcdPosition( 0, 0 );
        		lcdPrintf( "Data Loading... " );
            	pattern = 245;
            	cnt1 = 0;
        	}
        	break;

    case 245:
        	/* タイトル転送、転送準備 */
        	printf( "\n" );
        	printf( "Run Data Out\n" );
        	//printf( "Pattern, Sensor, 角度, アナログ値, サーボPWM, " );
        	//printf( "左前PWM, 右前PWM, 左後PWM, 右後PWM, エンコーダ\n" );
        	pattern = 246;
        	break;

    case 246:
        	/* データ転送 */
        	/* 終わりのチェック */
        	if( ((char)readI2CEeprom( saveSendIndex )==203 ) ||
								(saveSendIndex >= 0x8000/*0x1ffff*/) ) {	
            	pattern = 247;
            	setBeepPatternS( 0xff00 );
            	cnt1 = 0;
            	break;
        	}
		
			/* 空データのチェック */
			if( readI2CEeprom( saveSendIndex )==0 ) {
				data_lost++;
				saveSendIndex += 16;
				break;
			}

        /* データの転送 */
        printf( "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
            /* 00 パターン 	*/
            (char)readI2CEeprom( saveSendIndex+0 ),
            /* 01 センサ 		*/
            (char)readI2CEeprom( saveSendIndex+1 ),
			/* 02左前モータ 	*/
			(signed char)readI2CEeprom( saveSendIndex+2 ),
			/* 03 右前モータ 	*/ 
            (signed char)readI2CEeprom( saveSendIndex+3 ), 
			/* 04 左後モータ 	*/
			(signed char)readI2CEeprom( saveSendIndex+4 ),
			/* 05 右後モータ 	*/ 
            (signed char)readI2CEeprom( saveSendIndex+5 ), 
			/* 06 坂道センサ アナログ 	*/ 
            (signed char)readI2CEeprom( saveSendIndex+6 ), 
			/* 07 ステア角 	*/ 
            (signed char)readI2CEeprom( saveSendIndex+7 ), 
			/* 08 iAngle値 */ 
            (signed char)readI2CEeprom( saveSendIndex+8 ), 
			/* 09 iServoPwm値	*/
			(char)readI2CEeprom( saveSendIndex+9 ),
			/* 10 st_mode 		*/
            (char)readI2CEeprom( saveSendIndex+10 ),
			/* 11 l_tako値 	*/ 
            (char)readI2CEeprom( saveSendIndex+11 ), 
			/* 12 r_tako値 	*/ 
            (char)readI2CEeprom( saveSendIndex+12 ),
			/* 13 cnt1値 	*/ 
            (signed char)readI2CEeprom( saveSendIndex+13 ),
			/* 14 10ms間のエンコーダカウント	 	*/ 
            (char)readI2CEeprom( saveSendIndex+14 ),
			/* 15 設定速度 	*/ 
            (char)readI2CEeprom( saveSendIndex+15 )
        );

        saveSendIndex += 16;
		break;
		
	case 247:
        /* 転送終了 */
		lcdPosition( 0, 0 );
        lcdPrintf( "Lost Data=%03d0ms", data_lost );
        break;
		
    default:
        break;
    }
    }
}

/************************************************************************/
/* R8C/38A スペシャルファンクションレジスタ(SFR)の初期化                */
/************************************************************************/
void init( void )
{
    int     i;

    /* クロックをXINクロック(20MHz)に変更 */
    prc0  = 1;                          /* プロテクト解除               */
    cm13  = 1;                          /* P4_6,P4_7をXIN-XOUT端子にする*/
    cm05  = 0;                          /* XINクロック発振              */
    for(i=0; i<50; i++ );               /* 安定するまで少し待つ(約10ms) */
    ocd2  = 0;                          /* システムクロックをXINにする  */
    prc0  = 0;                          /* プロテクトON                 */

    /* ポートの入出力設定 */

    /*  PWM(予備)       右前M_PMW       左前M_PWM       ブザー
        L2センサ      	L1センサ	    R1センサ      	R2センサ  		*/
    p0   = 0x00;
    prc2 = 1;                           /* PD0のプロテクト解除          */
    pd0  = 0xf0;

    /*  Dセンサ変調	    ｽﾀｰﾄﾊﾞｰ         RxD0            TxD0
        none            none            none            none          	*/
    pur0 |= 0x04;                       /* P1_3～P1_0のプルアップON     */
    p1  = 0x00;
    pd1 = 0x90;

    /*  右前M_方向      ステアM_方向    ステアM_PWM     右後M_PWM
        右後M_方向      左後M_PWM       左後M_方向      左前M_方向      */
    p2  = 0x00;
    pd2 = 0xff;

    /*  EEPROM_SDA      none            EEPROM_SCL      none
        none            エンコーダB相   none            エンコーダA相   */
    p3  = 0x00;
    pd3 = 0x5a;

    /*  XOUT            XIN             ボード上のLED   none
        none            VREF            none            none            */
    p4  = 0x20;                         /* P4_5のLED:初期は点灯         */
    pd4 = 0xb8;

    /*  SW1            	液晶E           液晶RW          液晶RS
        液晶D7/SW2      液晶D6/SW3      液晶D5/SW4      液晶D4/SW5      */
    p5  = 0x00;
    pd5 = 0x7f;

    /*  none            none            GND LINE        none
        none            none            none            none            */
    p6  = 0x00;
	p6_5 = 0;		// GND LINE
    pd6 = 0xff;

    /*  AD7(予備)       坂道センサ AD6  R2センサ AD5    R1センサ AD4
        L2センサ AD3 	角度VR AD2      Cセンサ AD1  	L1センサ AD0  	*/
    p7  = 0x00;
    pd7 = 0x00;

    /*  EEPROM中継      EEPROM中継      Enc B相中継     Enc A相中継
        none            none            none            none      		*/
    //pur2 |= 0x03;                     /* P8_7～P8_0のプルアップON     */
    p8  = 0x00;
    pd8 = 0x00;

    /*  -               -               ﾌﾟｯｼｭｽｲｯﾁ       坂道センサ発光
        右前M_Free      左前M_Free      右後M_Free      左後M_Free      */
    p9  = 0x00;
    pd9 = 0x1f;

    /* タイマRBの設定 */
    /* 割り込み周期 = 1 / 20[MHz]   * (TRBPRE+1) * (TRBPR+1)
                    = 1 / (20*10^6) * 200        * 100
                    = 0.001[s] = 1[ms]
		(trbpre+1)×(trbpr+1) =	20000	1kHz	200 100
								10000	2kHz	100 100
								 5000	4kHz	100  50
								 4000			100	 40	割り込み周期 200[μs]	
								 				 10  40	割り込み周期  20[μs]	
    */
    trbmr  = 0x00;                      /* 動作モード、分周比設定       */
    trbpre = 200-1;                    	/* プリスケーラレジスタ         */
    trbpr  = 100-1;                    	/* プライマリレジスタ           */
    trbic  = 0x06;                      /* 割り込み優先レベル設定       */
    trbcr  = 0x01;                      /* カウント開始                 */

    /* A/Dコンバータの設定 */
    admod   = 0x33;                     /* 繰り返し掃引モードに設定		*/
    adinsel = 0xb0;                     /* 入力端子P7_1	Cセンサ		    */
    adcon1  = 0x30;                     /* A/D動作可能                  */
    asm(" nop ");                       /* φADの1サイクルウエイト入れる*/
    adcon0  = 0x01;                     /* A/D変換スタート              */

    /* タイマRC PWMモード設定(左前モータ、右前モータ) */
    trcpsr0 = 0x40;                     /* TRCIOA,B端子の設定           */
    trcpsr1 = 0x33;                     /* TRCIOC,D端子の設定           */
    trcmr   = 0x0f;                     /* PWMモード選択ビット設定      */
    trccr1  = 0x8e;                     /* ｿｰｽｶｳﾝﾄ:f1,初期出力の設定    */
    trccr2  = 0x00;                     /* 出力レベルの設定             */
    trcgra  = TRC_MOTOR_CYCLE - 1;      /* 周期設定                     */
    trcgrb  = trcgrb_buff = trcgra;     /* P0_5端子のON幅(左前モータ)   */
    trcgrc  = trcgra;                   /* P0_7端子のON幅(予備)         */
    trcgrd  = trcgrd_buff = trcgra;     /* P0_6端子のON幅(右前モータ)   */
    trcic   = 0x07;                     /* 割り込み優先レベル設定       */
    trcier  = 0x01;                     /* IMIAを許可                   */
    trcoer  = 0x01;                     /* 出力端子の選択               */
    trcmr  |= 0x80;                     /* TRCカウント開始              */

    /* タイマRD リセット同期PWMモード設定(左後ﾓｰﾀ、右後ﾓｰﾀ、ｻｰﾎﾞﾓｰﾀ) */
    trdpsr0 = 0x08;                     /* TRDIOB0,C0,D0端子設定        */
    trdpsr1 = 0x05;                     /* TRDIOA1,B1,C1,D1端子設定     */
    trdmr   = 0xf0;                     /* バッファレジスタ設定         */
    trdfcr  = 0x01;                     /* リセット同期PWMモードに設定  */
    trdcr0  = 0x20;                     /* ソースカウントの選択:f1      */
    trdgra0 = trdgrc0 = TRD_MOTOR_CYCLE - 1;    /* 周期設定             */
    trdgrb0 = trdgrd0 = 0;              /* P2_2端子のON幅(左後モータ)   */
    trdgra1 = trdgrc1 = 0;              /* P2_4端子のON幅(右後モータ)   */
    trdgrb1 = trdgrd1 = 0;              /* P2_5端子のON幅(サーボモータ) */
    trdoer1 = 0xcd;                     /* 出力端子の選択               */
    trdstr  = 0x0d;                     /* TRD0カウント開始             */
#if 0	
	/* タイマRG （位相計数モード）の設定 */
    timsr   = 0xc0;                     /* TRGCLKA,TRGCLKB端子割り当て 	*/
	trgcntc = 0xff;						/* 位相計数モードのカウント		*/
    trgmr   = 0x82;                     /* TRGのカウント開始            */
#endif

#if 1	
	/* タイマRG タイマモード(両エッジでカウント)の設定 */
    timsr = 0x40;                       /* TRGCLKA端子 P3_0に割り当てる */
    trgcr = 0x15;                       /* TRGCLKA端子の両エッジでカウント*/
    trgmr = 0x80;                       /* TRGのカウント開始            */
#endif
}

/************************************************************************/
/* タイマRB 割り込み処理  (1ms間隔)                                  	*/
/************************************************************************/
#pragma interrupt /B intTRB(vect=24)
void intTRB( void )
{
    unsigned int i;
	unsigned int j;
	signed int n, angle;

    asm(" fset I ");                    		/* タイマRB以上の割り込み許可   */
	
	/* サーボモータ制御 */
	servoControl();
/*	
	TRB_cnt ++;
	if( TRB_cnt >= 2 ){
		TRB_cnt = 0;
*/		
		cnt1++;
		cnt_st++;
		cnt_c ++;
		cnt_cc ++;
		cnt_Cin ++;
		cnt_CCont ++;
		cnt_run ++;
	
		angle = getServoAngle();
#if 0	
		TRB_cnt_Enc ++;	
		if( TRB_cnt_Enc >= 2 ){					// 2msごと実行
			TRB_cnt_Enc = 0;
		
			/* エンコーダ制御（2.0ms間カウント値） */
			i = trg;// << 1;
			iEncoder      =  i - uEncoderBuff;
			lEncoderTotal += iEncoder;
			uEncoderBuff  =  i;
		}
#endif	
		TRB_cnt_Power ++;	
		if( TRB_cnt_Power >= 5 ){					// 5msごと実行
			TRB_cnt_Power = 0;	
			/* コーナリングパワー自動調整 */
			if( pattern == 12 || pattern == 15 ){
				Basic_run_power_AP( angle );
			}
		}
	
		/* サーボモータ制御 */
		//servoControl();
		servoControl2();

		if( pattern <= 1 || pattern == 203 ){
			/* LCD表示制御　*/
			lcdShowProcess();
		
			/* 拡張スイッチ制御 */
			switchProcess();
		}
	
		/* ボリューム平均化処理 */
		cnt_int++;
		switch( cnt_int ){
		
			case 1:
				AD_b[0] = ad2;	//AD_DRB>>6;
				AD_b_avg = ( AD_b[0] + AD_b[1] + AD_b[2] + AD_b[3] ) >> 2;
				break;
		
			case 2:
				AD_b[1] = ad2;	//AD_DRB>>6;
				AD_b_avg = ( AD_b[0] + AD_b[1] + AD_b[2] + AD_b[3] ) >> 2;
				break;
		
			case 3:
				AD_b[2] = ad2;	//AD_DRB>>6;
				AD_b_avg = ( AD_b[0] + AD_b[1] + AD_b[2] + AD_b[3] ) >> 2;
				break;
			
			case 4:
				cnt_int = 0;
				AD_b[3] = ad2;	//AD_DRB>>6;
				AD_b_avg = ( AD_b[0] + AD_b[1] + AD_b[2] + AD_b[3] ) >> 2;
				break;
		}
	
		/* 坂道検出確認　*/
		switch( slope_AD_get() ){
			case 0:
				cnt_sl_up = 0;
				cnt_sl_dn = 0;
				slope_get = 0;
			case 1:
				cnt_sl_up++;
				cnt_sl_dn = 0;
				if( cnt_sl_up >= 10 ){
					cnt_sl_up = 0;
					slope_get = 1;
				}
				break;
			case -1:
				cnt_sl_dn++;
				cnt_sl_up = 0;
				if( cnt_sl_dn >= 10 ){
					cnt_sl_dn = 0;
					slope_get = -1;
				}
				break;
			default:
				break;
		}
	 		 
		/* 坂道センサ点滅処理 */
		iTimer3++;
		switch( iTimer3 ){
			case 1:
				slope_sensor( 0 );
				break;
			case 2:
				AD_SL_OFF = 0xff - (ad6>>2);
				break;
			case 3:
				slope_sensor( 1 );
				break;
			case 4:
				AD_SL_ON = 0xff - (ad6>>2);
				AD_SL_P = AD_SL_ON - AD_SL_OFF;
				iTimer3 = 0;
				break;
			default:
				break;
		}

		/* 10回中1回実行する処理 */
		iTimer10++;
		switch( iTimer10 ) {
		    case 1:
				n = angle;
				if( n < 0 ){
					n = - n;
				}
				iAngle = n - Angle_buff;
				Angle_buff = n;
		    	break;

		   	case 2:
				/* データ保存関連 */
		       	if( saveFlag ) {
					saveData[0]  = pattern;      					/* パターン               	*/
		           	saveData[1]  = sensor_inp( MASK11111 );			/* デジタルセンサ		  	*/
					saveData[6]  = getBarPitch();					/* 坂道センサAD				*/
					saveData[7]  = angle;							/* サーボ角度				*/
					saveData[8]  = iAngle;							/* iAngle					*/
					saveData[9]  = st_mode;//cnt_sl_st;//st_mode;//SP_Control_F;//AutoPower;//Center_Set;//cnt_sl_st;//sl_bt;//rear_up;//SL_Curve;//st;//iAD_RL;//st;//slope_run;//rear_up;//LC_No_Sub;//iServoPwm; 					/* iServoPwm		        */
		           	saveData[10] = Gain;//SP_Control_R;//Gain;//slope_AD_get();//SL_Curve;//iAD_L;//iAD_R;//st_mode;//DG_sup;LC_No; //AD_P_C;	st_mode             	*/
					saveData[11] = AD_L1>>2;//DsensL2;	/* l_tako               	*/
					saveData[12] = AD_R1>>2;//DsensL1;	/* r_tako 					*/
					//saveData[13] = cnt1;							/* cnt1						*/
					saveData[14] = iEncoder;						/* エンコーダ				*/
		           	//saveData[15] = CL_out;//cnt1;					/* 設定速度					*/
		           	setPageWriteI2CEeprom( saveIndex, 16, saveData );
		           	saveIndex += 16;
		           	if( saveIndex >= 0x8000/*0x1ffff*/ ) saveFlag = 0;
		       	}
		       	break;

		   	case 3:
				/* エンコーダ制御 */
		        i = trg;
		        iEncoder       = i - uEncoderBuff;
		        lEncoderTotal += iEncoder;
		        uEncoderBuff = i;
		       	break;

		    case 4:
		       	break;
		
			case 5:
		       	break;
		
			case 6:
		   		break;

		   	case 7:
		      	break;

		   	case 8:
				if( lcd_bank != 6 ){
					cntLED++;
					if( cntLED <= 5 ){
						p4_5 = 1;
					}else if( cntLED <= 10 ){
						p4_5 = 0;
					}else if( cntLED <= 15 ){
						p4_5 = 1;
					}else if( cntLED <= 100 ){
						p4_5 = 0;
					}else{
						cntLED = 0;
					}
				}
		       	break;

		   	case 9:
				/* コースアウトチェック	*/
			
				if( run_start ){
			
					if( ( sensor_inp(MASK10100) == 0x14 && pattern != 41 && pattern != 43 ) 
					 || ( sensor_inp(MASK00101) == 0x05 && pattern != 31 && pattern != 33 ) ){
						iTimer50++;
						if( iTimer50 >= 5 ){
							c_out = 1;
						}
					}else {
		        		iTimer50 = 0;
					}
		
					if( sensor_inp(MASK11111) == 0x0 ) {				
																			
						iTimer300++;
						if( iTimer300 >= 20 ){
							c_out = 1;
						}
					}else {
		        		iTimer300 = 0;
					} 
		
					if( iEncoder <= 20 && pattern != 202 && pattern != 203 ) {				
																	
						iTimer990++;
						if( iTimer990 >= 30 ){
							c_out = 1;
						}
					}else {
		        		iTimer990 = 0;
					}
				
					if( angle <= -135 ) {				
																	
						iTimer1000++;
						if( iTimer1000 >= 100 ){
							c_out = 1;
						}
					}else {
			       		iTimer1000 = 0;
					}
			
					if( angle >= 135 ) {				
																	
						iTimer1001++;
						if( iTimer1001 >= 100 ){
							c_out = 1;
						}
					}else {
			       		iTimer1001 = 0;
					}
				}
		       	break;

		    case 10:
		       	/* iTimer10変数の処理 */
		       	iTimer10 = 0;
		       	break;
		}
#if 0
	}
#endif
}

/************************************************************************/
/* タイマRC 割り込み処理                                                */
/************************************************************************/
#pragma interrupt intTRC(vect=7)
void intTRC( void )
{
    trcsr &= 0xfe;

    /* タイマRC　デューティ比の設定 */
    trcgrb = trcgrb_buff;
    trcgrd = trcgrd_buff;
}

/************************************************************************/
/* センサ状態検出                                                       */
/* 引数　 マスク値                                                      */
/* 戻り値 センサ値                                                      */
/************************************************************************/
unsigned char sensor_inp( unsigned char mask )
{
    volatile unsigned char sensor;

	static volatile unsigned char L2;
	static volatile unsigned char L1;
	static volatile unsigned char C;
	static volatile unsigned char R1;
	static volatile unsigned char R2;
	
	L2_data = L2_get();
	L1_data = L1_get();
	C_data  = C_get();
	R1_data = R1_get();
	R2_data = R2_get();
	
	L2 = ( L2_data << 4 ) & 0x10;
	L1 = ( L1_data << 3 ) & 0x08;
	C  = ( C_data << 2 ) & 0x04;
	R1 = ( R1_data << 1 ) & 0x02;
	R2 = ( R2_data ) & 0x01;

    sensor  = L2 | L1 | C | R1 | R2 ;
				
    sensor &= mask;

    return sensor;
}

/************************************************************************/
/* L2センサデジタル読み込み                                       		*/
/* 戻り値 	反応あり:1													*/
/* 			反応なし:0													*/
/*											                            */
/************************************************************************/
unsigned char L2_get( void )
{
    volatile unsigned char	s;

	//if( AD_P_L2 >= DsensL2 ){
	if( (AD_L2>>2) >= DsensL2 ){
		s = 0;
		
	}else{
		s = 1;
	}

    return  s;
}

/************************************************************************/
/* L1センサデジタル読み込み                                       		*/
/* 戻り値 	反応あり:1													*/
/* 			反応なし:0													*/
/*											                            */
/************************************************************************/
unsigned char L1_get( void )
{
    volatile unsigned char	s;

	if( (AD_L1>>2) >= DsensL1 ){
		s = 0;
		
	}else{
		s = 1;
	}

    return  s;
}

/************************************************************************/
/* Cセンサデジタル読み込み                                       		*/
/* 戻り値 	反応あり:1													*/
/* 			反応なし:0													*/
/*											                            */
/************************************************************************/
unsigned char C_get( void )
{
    volatile unsigned char	s;

	//if( AD_P_C >= DsensC ){
	if( (AD_C>>2) >= DsensC ){
		s = 0;
		
	}else{
		s = 1;
	}

    return  s;
}

/************************************************************************/
/* R1センサデジタル読み込み                                       		*/
/* 戻り値 	反応あり:1													*/
/* 			反応なし:0													*/
/*											                            */
/************************************************************************/
unsigned char R1_get( void )
{
    volatile unsigned char	s;

	if( (AD_R1>>2) >= DsensR1 ){
		s = 0;
		
	}else{
		s = 1;
	}

    return  s;
}

/************************************************************************/
/* R2センサデジタル読み込み                                       		*/
/* 戻り値 	反応あり:1													*/
/* 			反応なし:0													*/
/*											                            */
/************************************************************************/
unsigned char R2_get( void )
{
    volatile unsigned char	s;

	//if( AD_P_R2 >= DsensR2 ){
	if( (AD_R2>>2) >= DsensR2 ){
		s = 0;
		
	}else{
		s = 1;
	}

    return  s;
}

/************************************************************************/
/* L1,R1センサデジタルセンシング感度上げ処理                      		*/
/* 引数　　 なし														*/
/* 戻り値 	なし														*/
/*											                            */
/************************************************************************/
void DsensUp2_Set( void )
{
	DsensL1 = data_buff[DF_ADsensL1] + 25;
	DsensR1 = data_buff[DF_ADsensR1] + 25;
}

/************************************************************************/
/* L1,R1センサデジタルセンシング感度戻し処理                      		*/
/* 引数　　 なし														*/
/* 戻り値 	なし														*/
/*											                            */
/************************************************************************/
void DsensUp2_ReSet( void )
{
	DsensL1 = data_buff[DF_ADsensL1];
	DsensR1 = data_buff[DF_ADsensR1];
}

/************************************************************************/
/* L2,C,R2センサデジタルセンシング感度上げ処理（増感量小）         		*/
/* 引数　　 なし														*/
/* 戻り値 	なし														*/
/*											                            */
/************************************************************************/
void DsensUp3Lo_Set( void )
{
	DsensL2 = data_buff[DF_ADsensL2] + 10;
	DsensC  = data_buff[DF_ADsensC]  + 10;
	DsensR2 = data_buff[DF_ADsensR2] + 10;
}

/************************************************************************/
/* L2,C,R2センサデジタルセンシング感度上げ処理（増感量大）         		*/
/* 引数　　 なし														*/
/* 戻り値 	なし														*/
/*											                            */
/************************************************************************/
void DsensUp3Hi_Set( void )
{
	DsensL2 = data_buff[DF_ADsensL2] + 30;
	DsensC  = data_buff[DF_ADsensC]  + 10;
	DsensR2 = data_buff[DF_ADsensR2] + 30;
}

/************************************************************************/
/* L2,C,R2センサデジタルセンシング感度戻し処理			         		*/
/* 引数　　 なし														*/
/* 戻り値 	なし														*/
/*											                            */
/************************************************************************/
void DsensUp3_ReSet( void )
{
	DsensL2 = data_buff[DF_ADsensL2];
	DsensC  = data_buff[DF_ADsensC] ;
	DsensR2 = data_buff[DF_ADsensR2];
}

/************************************************************************/
/* アナログセンサ基板TypeS Ver.2のスタートバー検出センサ読み込み        */
/* 引数　 なし                                                          */
/* 戻り値 0:スタートバーなし 1:スタートバーあり                         */
/************************************************************************/
unsigned char startbar_get( void )
{
    unsigned char sensor;

    sensor = ~p1_6 & 0x01;

    return sensor;
}

/************************************************************************/
/* 坂道検出アナログセンサ読み込み                                       */
/* 戻り値 	上り坂:1													*/
/* 			下り坂:-1													*/
/*			坂なし:0						                            */
/************************************************************************/
signed char slope_AD_get( void )
{
    volatile signed char	s_sens;

	if( AD_SL_P >= ( AD_SL0 + data_buff[DF_SL_up_sens] ) ){				/* 上り坂検出　*/
		s_sens = 1;
		
	}else if( AD_SL_P <= (AD_SL0 + (signed char)data_buff[DF_SL_dn_sens] ) ){			/* 下り坂検出 */
		s_sens = -1;
		
	}else{
		s_sens = 0;
	}

    return  s_sens;
}

/************************************************************************/
/* モータドライブ基板TypeS上のプッシュスイッチ値読み込み                */
/* 引数　 なし                                                          */
/* 戻り値 スイッチ値 0:OFF 1:ON                                         */
/************************************************************************/
unsigned char pushsw_get( void )
{
    volatile unsigned char p_sw;

    p_sw = ~p9_5 & 0x01;

    return p_sw;
}

/************************************************************************/
/* 後輪の速度制御2 ディップスイッチには関係しないmotor関数              */
/* 引数　 左モータ:-100～100 , 右モータ:-100～100                       */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/* 戻り値 なし                                                          */
/************************************************************************/
void motor2_r( int accele_l, int accele_r )
{
	/* PWMの上限の設定 */
    if( accele_l >  100 ) accele_l =  100;
    if( accele_l < -100 ) accele_l = -100;
	if( accele_r >  100 ) accele_r =  100;
    if( accele_r < -100 ) accele_r = -100;
	
	saveData[4] = accele_l;            /* ログ保存                     */
    saveData[5] = accele_r;            /* ログ保存                     */
	
    /* 左後モータ */
    if( accele_l >= 0 ) {
        p2_1 = 0;
        trdgrd0 = (long)( TRD_MOTOR_CYCLE - 2 ) * accele_l / 100;
    } else {
        p2_1 = 1;
        trdgrd0 = (long)( TRD_MOTOR_CYCLE - 2 ) * ( -accele_l ) / 100;
    }

    /* 右後モータ */
    if( accele_r >= 0 ) {
        p2_3 = 0;
        trdgrc1 = (long)( TRD_MOTOR_CYCLE - 2 ) * accele_r / 100;
    } else {
        p2_3 = 1;
        trdgrc1 = (long)( TRD_MOTOR_CYCLE - 2 ) * ( -accele_r ) / 100;
    }
}

/************************************************************************/
/* 後輪の速度制御3 エンコーダによる速度制御（通常走行）                 */
/* 引数　 左モータ:-100～100 , 右モータ:-100～100                       */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/************************************************************************/
void motor3_r( int setsp, int accele_l, int accele_r )
{
    volatile unsigned int    work;
	
	if( iEncoder >= ( setsp + 13 ) ) {
		accele_l = -10;
		accele_r = -10;
	} else if( iEncoder >= ( setsp + 9 ) ) {
		accele_l = -7;
		accele_r = -7;
	} else if( iEncoder >= ( setsp + 4 ) ) {
		accele_l = -5;
		accele_r = -5;
	} else if( iEncoder >= setsp ) {
		accele_l = 0;
		accele_r = 0;
	}else {
	}
	
	/* PWMの上限の設定 */
    if( accele_l >  100 ) accele_l =  100;
    if( accele_l < -100 ) accele_l = -100;
	if( accele_r >  100 ) accele_r =  100;
    if( accele_r < -100 ) accele_r = -100;

    saveData[4] = accele_l;            /* ログ保存                     */
    saveData[5] = accele_r;            /* ログ保存                     */
	saveData[15] = setsp;
	
	/* 左後モータ */
    if( accele_l >= 0 ) {
        p2_1 = 0;
        trdgrd0 = (long)( TRD_MOTOR_CYCLE - 2 ) * accele_l / 100;
    } else {
        p2_1 = 1;
        trdgrd0 = (long)( TRD_MOTOR_CYCLE - 2 ) * ( -accele_l ) / 100;
    }

    /* 右後モータ */
    if( accele_r >= 0 ) {
        p2_3 = 0;
        trdgrc1 = (long)( TRD_MOTOR_CYCLE - 2 ) * accele_r / 100;
    } else {
        p2_3 = 1;
        trdgrc1 = (long)( TRD_MOTOR_CYCLE - 2 ) * ( -accele_r ) / 100;
    }
}

/************************************************************************/
/* 後輪の速度制御6 エンコーダによる速度制御（ブレーキモード走行）       */
/* 引数　 左モータ:-100～100 , 右モータ:-100～100                       */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/************************************************************************/
void motor6_r( int setsp, int accele_l, int accele_r )
{
    volatile unsigned int    work;
	
	if( iEncoder >= ( setsp + 5 ) ) {
		accele_l = -80;
		accele_r = -80;
	} else if( iEncoder >= ( setsp + 3 ) ) {
		accele_l = -80;
		accele_r = -80;
	} else if( iEncoder >= ( setsp + 1 ) ) {
		accele_l = -30;
		accele_r = -30;
	} else if( iEncoder >= setsp ) {
		accele_l =  0;
		accele_r =  0;
	}else {
	}
	
	/* PWMの上限の設定 */
    if( accele_l >  100 ) accele_l =  100;
    if( accele_l < -100 ) accele_l = -100;
	if( accele_r >  100 ) accele_r =  100;
    if( accele_r < -100 ) accele_r = -100;

    saveData[4] = accele_l;            /* ログ保存                     */
    saveData[5] = accele_r;            /* ログ保存                     */
	saveData[15] = setsp;

	/* 左後モータ */
    if( accele_l >= 0 ) {
        p2_1 = 0;
        trdgrd0 = (long)( TRD_MOTOR_CYCLE - 2 ) * accele_l / 100;
    } else {
        p2_1 = 1;
        trdgrd0 = (long)( TRD_MOTOR_CYCLE - 2 ) * ( -accele_l ) / 100;
    }

    /* 右後モータ */
    if( accele_r >= 0 ) {
        p2_3 = 0;
        trdgrc1 = (long)( TRD_MOTOR_CYCLE - 2 ) * accele_r / 100;
    } else {
        p2_3 = 1;
        trdgrc1 = (long)( TRD_MOTOR_CYCLE - 2 ) * ( -accele_r ) / 100;
    }
}

/************************************************************************/
/* 前輪の速度制御2 ディップスイッチには関係しないmotor関数              */
/* 引数　 左モータ:-100～100 , 右モータ:-100～100                       */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/* 戻り値 なし                                                          */
/************************************************************************/
void motor2_f( int accele_l, int accele_r )
{	
	/* PWMの上限の設定 */
    if( accele_l >  100 ) accele_l =  100;
    if( accele_l < -100 ) accele_l = -100;
	if( accele_r >  100 ) accele_r =  100;
    if( accele_r < -100 ) accele_r = -100;
	
	saveData[2] = accele_l;            /* ログ保存                     */
    saveData[3] = accele_r;            /* ログ保存                     */
	
    /* 左前モータ */
    if( accele_l >= 0 ) {
        p2_0 = 0;
    } else {
        p2_0 = 1;
        accele_l = -accele_l;
    }
    if( accele_l <= 5 ) {
        trcgrb = trcgrb_buff = trcgra;
    } else {
        trcgrb_buff = (unsigned long)(TRC_MOTOR_CYCLE-2) * accele_l / 100;
    }

    /* 右前モータ */
    if( accele_r >= 0 ) {
        p2_7 = 0;
    } else {
        p2_7 = 1;
        accele_r = -accele_r;
    }
    if( accele_r <= 5 ) {
        trcgrd = trcgrd_buff = trcgra;
    } else {
        trcgrd_buff = (unsigned long)(TRC_MOTOR_CYCLE-2) * accele_r / 100;
    }
}

/************************************************************************/
/* 前輪の速度制御3 エンコーダによる速度制御（通常走行）                 */
/* 引数　 左モータ:-100～100 , 右モータ:-100～100                       */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/************************************************************************/
void motor3_f( int setsp, int accele_l, int accele_r )
{	
	if( iEncoder >= ( setsp + 13 ) ) {
		accele_l = -10;
		accele_r = -10;
	} else if( iEncoder >= ( setsp + 9 ) ) {
		accele_l = -7;
		accele_r = -7;
	} else if( iEncoder >= ( setsp + 4 ) ) {
		accele_l = -5;
		accele_r = -5;
	} else if( iEncoder >= setsp ) {
		accele_l = 0;
		accele_r = 0;
	}else {
	}
	
	/* PWMの上限の設定 */
    if( accele_l >  100 ) accele_l =  100;
    if( accele_l < -100 ) accele_l = -100;
	if( accele_r >  100 ) accele_r =  100;
    if( accele_r < -100 ) accele_r = -100;

    saveData[2] = accele_l;             /* ログ保存                     */
    saveData[3] = accele_r;             /* ログ保存                     */
	saveData[15] = setsp;
	
	/* 左前モータ */
    if( accele_l >= 0 ) {
        p2_0 = 0;
    } else {
        p2_0 = 1;
        accele_l = -accele_l;
    }
    if( accele_l <= 5 ) {
        trcgrb = trcgrb_buff = trcgra;
    } else {
        trcgrb_buff = (unsigned long)(TRC_MOTOR_CYCLE-2) * accele_l / 100;
    }

    /* 右前モータ */
    if( accele_r >= 0 ) {
        p2_7 = 0;
    } else {
        p2_7 = 1;
        accele_r = -accele_r;
    }
    if( accele_r <= 5 ) {
        trcgrd = trcgrd_buff = trcgra;
    } else {
        trcgrd_buff = (unsigned long)(TRC_MOTOR_CYCLE-2) * accele_r / 100;
    }
}

/************************************************************************/
/* 前輪の速度制御6 エンコーダによる速度制御（ブレーキモード走行）       */
/* 引数　 左モータ:-100～100 , 右モータ:-100～100                       */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/************************************************************************/
void motor6_f( int setsp, int accele_l, int accele_r )
{	
	if( iEncoder >= ( setsp + 5 ) ) {
		accele_l = -100;
		accele_r = -100;
	} else if( iEncoder >= ( setsp + 3 ) ) {
		accele_l = -100;
		accele_r = -100;
	} else if( iEncoder >= ( setsp + 1 ) ) {
		accele_l = -50;
		accele_r = -50;
	} else if( iEncoder >= setsp ) {
		accele_l =  0;
		accele_r =  0;
	}else {
	}

	/* PWMの上限の設定 */
    if( accele_l >  100 ) accele_l =  100;
    if( accele_l < -100 ) accele_l = -100;
	if( accele_r >  100 ) accele_r =  100;
    if( accele_r < -100 ) accele_r = -100;
	
    saveData[2] = accele_l;             /* ログ保存                     */
    saveData[3] = accele_r;             /* ログ保存                     */
	saveData[15] = setsp;
	
	/* 左前モータ */
    if( accele_l >= 0 ) {
        p2_0 = 0;
    } else {
        p2_0 = 1;
        accele_l = -accele_l;
    }
    if( accele_l <= 5 ) {
        trcgrb = trcgrb_buff = trcgra;
    } else {
        trcgrb_buff = (unsigned long)(TRC_MOTOR_CYCLE-2) * accele_l / 100;
    }

    /* 右前モータ */
    if( accele_r >= 0 ) {
        p2_7 = 0;
    } else {
        p2_7 = 1;
        accele_r = -accele_r;
    }
    if( accele_r <= 5 ) {
        trcgrd = trcgrd_buff = trcgra;
    } else {
        trcgrd_buff = (unsigned long)(TRC_MOTOR_CYCLE-2) * accele_r / 100;
    }
}	
		
/************************************************************************/
/* 後モータ停止動作（ブレーキ、フリー）                                 */
/* 引数　 左モータ:FREE or BRAKE , 右モータ:FREE or BRAKE               */
/* 戻り値 なし                                                          */
/************************************************************************/
void motor_mode_r( int mode_l, int mode_r )
{
    if( mode_l ) {
        p9_0 = 1;
    } else {
        p9_0 = 0;
    }
    if( mode_r ) {
        p9_1 = 1;
    } else {
        p9_1 = 0;
    }
}

/************************************************************************/
/* 前モータ停止動作（ブレーキ、フリー）                                 */
/* 引数　 左モータ:FREE or BRAKE , 右モータ:FREE or BRAKE               */
/* 戻り値 なし                                                          */
/************************************************************************/
void motor_mode_f( int mode_l, int mode_r )
{
    if( mode_l ) {
        p9_2 = 1;
    } else {
        p9_2 = 0;
    }
    if( mode_r ) {
        p9_3 = 1;
    } else {
        p9_3 = 0;
    }
}

/************************************************************************/
/* サーボモータ制御                                                     */
/* 引数　 サーボモータPWM：-100～100                                    */
/*        0で停止、100で正転100%、-100で逆転100%                        */
/* 戻り値 なし                                                          */
/************************************************************************/
void servoPwmOut( int pwm )
{
	saveData[13] = pwm;
	
    if( pwm >= 0 ) {
        p2_6 = 0;
        trdgrd1 = (long)( TRD_MOTOR_CYCLE - 2 ) * pwm / 100;
    } else {
        p2_6 = 1;
        trdgrd1 = (long)( TRD_MOTOR_CYCLE- 2 ) * ( -pwm ) / 100;
    }
}

/************************************************************************/
/* ライン検出処理		                                                */
/* 戻り値 	0:ラインなし												*/
/* 			1:クロスラインあり		                                    */
/*			2:右ハーフラインあり										*/
/*			3:左ハーフラインあり										*/
/************************************************************************/
int line_check( void )
{
	line = 0;

	switch( sensor_inp(MASK10101) ){
		
		case 0x15:
			cnt_crossline++;
		
			if( cnt_crossline >= 3 ){
				cnt_crossline = 0;
				line = 1;
			}
			break;
		
		case 0x05:
			cnt_rightline++;
			
			if( cnt_rightline >= 3 ){
				cnt_rightline = 0;
				line = 2;
			}
			break;
		
		case 0x14:
			cnt_leftline++;
			
			if( cnt_leftline >= 3 ){
				cnt_leftline = 0;
				line = 3;
			}
			break;
		
		default:
			cnt_crossline = 0;
			cnt_rightline = 0;
			cnt_leftline = 0;
			break;
	}
	
    return line;
}

/************************************************************************/
/* クロスライン検出処理                                                 */
/* 戻り値 0:クロスラインなし 1:あり                                     */
/************************************************************************/
int check_crossline( void )
{
    volatile unsigned char b;
    volatile int ret;

    ret = 0;
    b = sensor_inp(MASK10101);
    if( b==0x15 ) {
        ret = 1;
    }
	/*b = sensor_inp(MASK11111);
    if( b==0x1f ) {
        ret = 1;
    }*/
    return ret;
}

/************************************************************************/
/* 右ハーフライン検出処理                                               */
/* 戻り値 0:なし 1:あり                                                 */
/************************************************************************/
int check_rightline( void )
{
    volatile unsigned char b;
    volatile int ret;

    ret = 0;
    b = sensor_inp(MASK00101);
    if( b==0x05 ) {
        ret = 1;
    }
    return ret;
}


/************************************************************************/
/* 左ハーフライン検出処理                                               */
/* 戻り値 0:なし 1:あり                                                 */
/************************************************************************/
int check_leftline( void )
{
    volatile unsigned char b;
    volatile int ret;

    ret = 0;
    b = sensor_inp(MASK10100);
    if( b==0x14 ) {
        ret = 1;
    }
    return ret;
}

/************************************************************************/
/* 坂道センサのLED制御 				                                    */
/* 引数　坂道センサ発光ダイオード制御 0:OFF 1:ON                        */
/************************************************************************/
void slope_sensor( unsigned char slope )
{	
	p9_4 = slope;
}

/************************************************************************/
/* ラインセンサのLED制御 			                                    */
/* 引数　ラインセンサ発光ダイオード制御 0:OFF 1:ON                      */
/************************************************************************/
void digital_sensor( unsigned char digital )
{	
	p1_7 = digital;
}

/************************************************************************/
/* 走行中の４輪基本制御 										        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void Basic_run_power( int angle )
{
			
		if( angle <= -15 ){

			if( angle < -95 ){
				motor_mode_f( F, F );
		    	motor_mode_r( B, F );
		
				motor2_f( 0 , 30 );									
				motor2_r( 0 , 30 );
			
			}else if( angle < -70 ){
				motor_mode_f( F, F );
	    		motor_mode_r( B, F );
		
				motor2_f( diff_fi(data_buff[DF_R450_Fi] - ( -70 - angle )), ( data_buff[DF_R450_Fo] - ( -70 - angle ) ) );									
				motor2_r( diff_ri(data_buff[DF_R450_Ri]), diff_ro(data_buff[DF_R450_Ro]) );
			
			}else if( angle < -60/*-53*/ ) {
				motor_mode_f( r4m_mode_fi/*F*/, r4m_mode_fo/*F*/ );
	    		motor_mode_r( r4m_mode_ri/*F*/, r4m_mode_ro/*B*/ );
		
				motor3_f( 52/*data_buff[DF_CNT_c]*/ , diff_fi(data_buff[DF_R450_Fi]), data_buff[DF_R450_Fo] );									
				motor3_r( 52/*/data_buff[DF_CNT_c]*/ , diff_ri(data_buff[DF_R450_Ri]), diff_ro(data_buff[DF_R450_Ro]) );

			}else{				
				motor_mode_f( r6m_mode_fi/*B*/, r6m_mode_fo/*F*/ );
		    	motor_mode_r( r6m_mode_ri/*F*/, r6m_mode_ro/*B*/ );
			
				motor3_f( data_buff[DF_CNT_c] , diff_fi(data_buff[DF_R600_Fi]), data_buff[DF_R600_Fo] );									
				motor3_r( data_buff[DF_CNT_c] , diff_ri(data_buff[DF_R600_Ri]), diff_ro(data_buff[DF_R600_Ro]) );
			
			}
		
		}else if( angle >= 15 ){
	
			if( angle > 95 ){
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
			
				motor2_f( 30 , 0 );						
				motor2_r( 30 , 0 );
				
			}else if( angle > 70 ){
				motor_mode_f( F, F );
	    		motor_mode_r( F, B );
		
				motor2_f( ( data_buff[DF_R450_Fo] + ( 70 - angle ) ), diff_fi(data_buff[DF_R450_Fi] + ( 70 - angle ) ) );									
				motor2_r( diff_ro(data_buff[DF_R450_Ro]) ,diff_ri(data_buff[DF_R450_Ri]) );
			
			}else if( angle > 60/*53*/ ) {
				motor_mode_f( r4m_mode_fo/*F*/, r4m_mode_fi/*F*/ );
	    		motor_mode_r( r4m_mode_ro/*B*/, r4m_mode_ri/*F*/ );
			
				motor3_f( 52/*data_buff[DF_CNT_c]*/ , data_buff[DF_R450_Fo], diff_fi(data_buff[DF_R450_Fi]) );									
				motor3_r( 52/*data_buff[DF_CNT_c]*/ , diff_ro(data_buff[DF_R450_Ro]) ,diff_ri(data_buff[DF_R450_Ri]) );
		
			}else{
				motor_mode_f( r6m_mode_fo/*F*/, r6m_mode_fi/*B*/ );
		    	motor_mode_r( r6m_mode_ro/*B*/, r6m_mode_ri/*F*/ );
			
				motor3_f( data_buff[DF_CNT_c] , data_buff[DF_R600_Fo], diff_fi(data_buff[DF_R600_Fi]) );									
				motor3_r( data_buff[DF_CNT_c] , diff_ro(data_buff[DF_R600_Ro]) ,diff_ri(data_buff[DF_R600_Ri]) );
		
			}
		
		}else{
			motor_mode_f( F, F );
	    	motor_mode_r( F, F );
				
			motor3_f( data_buff[DF_CNT_s] ,100 ,100 );
			motor3_r( data_buff[DF_CNT_s], 100, 100 );
		}
}

/************************************************************************/
/* 走行中の４輪基本制御 出力自動調整							        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void Basic_run_power_AP( int angle )
{
	//---------------------------------------------------------
		Speed_Now = iEncoder;
		Angle_Now = angle;
	
		if( Speed_Now >= Speed_Before ){				// 加速
			SP_Control_F = 1;
		}else{
			SP_Control_F = 0;
		}
		Speed_Before = Speed_Now;
		
		if( Angle_Now <= Angle_Before ){				// 切角減少
			SP_Control_R = 1;
		}else{
			SP_Control_R = 0;
		}
	
		Angle_Before = Angle_Now;
		
		if( !SP_Control_F && !SP_Control_R ){
				
			R600_Fo = data_buff[DF_R600_Fo];
			R600_Fi = data_buff[DF_R600_Fi];
			R600_Ro = data_buff[DF_R600_Ro];
			R600_Ri = data_buff[DF_R600_Ri];
			R450_Fo = data_buff[DF_R450_Fo];
			R450_Fi = data_buff[DF_R450_Fi];
			R450_Ro = data_buff[DF_R450_Ro];
			R450_Ri = data_buff[DF_R450_Ri];
		}
	//---------------------------------------------------------
	
			
		if( angle <= -15 ){

			if( angle < -95 ){
				//-----------------------------------------------------------------
				motor_mode_f( F, F );
		    	motor_mode_r( B, F );
		
				motor2_f( 0 , 30 );									
				motor2_r( 0 , 30 );
				
			}else if( angle < -70 ){							
				//-----------------------------------------------------------------
				motor_mode_f( F, F );
	    		motor_mode_r( B, F );
		
				motor2_f( diff_fi(data_buff[DF_R450_Fi] - ( -70 - angle )), ( data_buff[DF_R450_Fo] - ( -70 - angle ) ) );									
				motor2_r( diff_ri(data_buff[DF_R450_Ri]), diff_ro(data_buff[DF_R450_Ro]) );
				
			}else if( angle < /*-60*/-53/*-50*/ ) {		
				//-----------------------------------------------------------------
				motor_mode_f( r4m_mode_fi/*F*/, r4m_mode_fo/*F*/ );
	    		motor_mode_r( r4m_mode_ri/*F*/, r4m_mode_ro/*B*/ );
				
				switch( SP_Control_F ){
					case 1:
						if( R450_Fi <= 153 ){
							R450_Fi += 2;
						}
						break;
					case 0:
						if( R450_Fi >= 73 ){
							R450_Fi -= 2;
						}
						break;
					default:
						break;
				}
				
				switch( SP_Control_R ){
					case 1:
						if( R450_Ri <= 110 ){
							R450_Ri += 2;
						}
						break;
					case 0:
						if( R450_Ri >= 80 ){
							R450_Ri -= 2;
						}
						break;
					default:
						break;
				}
		
				motor3_f( 52/*data_buff[DF_CNT_c]*/ , diff_fi( R450_Fi ), R450_Fo );									
				motor3_r( 52/*data_buff[DF_CNT_c]*/ , diff_ri( R450_Ri ), diff_ro( R450_Ro ) );
				
			}else{										
				//-----------------------------------------------------------------
				motor_mode_f( r6m_mode_fi/*B*/, r6m_mode_fo/*F*/ );
		    	motor_mode_r( r6m_mode_ri/*F*/, r6m_mode_ro/*B*/ );
				
				switch( SP_Control_F ){
					case 1:
						if( R600_Fi <= 153 ){
							R600_Fi += 2;
						}
						break;
					case 0:
						if( R600_Fi >= 89 ){
							R600_Fi -= 2;
						}
						break;
					default:
						break;
				}
				
				switch( SP_Control_R ){
					case 1:
						if( R600_Ri <= 150 ){
							R600_Ri += 2;
						}
						break;
					case 0:
						if( R600_Ri >= 100 ){
							//R600_Ri -= 2;
						}
						break;
					default:
						break;
				}
			
				motor3_f( data_buff[DF_CNT_c] , diff_fi( R600_Fi ), R600_Fo );									
				motor3_r( data_buff[DF_CNT_c] , diff_ri( R600_Ri ), diff_ro( R600_Ro ) );
			
			}
		
		}else if( angle >= 15 ){
	
			if( angle > 95 ){
				//-----------------------------------------------------------------
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
			
				motor2_f( 30 , 0 );						
				motor2_r( 30 , 0 );
				
			}else if( angle > 70 ){
				//-----------------------------------------------------------------
				motor_mode_f( F, F );
	    		motor_mode_r( F, B );
		
				motor2_f( ( data_buff[DF_R450_Fo] + ( 70 - angle ) ), diff_fi(data_buff[DF_R450_Fi] + ( 70 - angle ) ) );									
				motor2_r( diff_ro(data_buff[DF_R450_Ro]) ,diff_ri(data_buff[DF_R450_Ri]) );
			
			}else if( angle > /*60*/53/*50*/ ) {
				//-----------------------------------------------------------------
				motor_mode_f( r4m_mode_fo/*F*/, r4m_mode_fi/*F*/ );
	    		motor_mode_r( r4m_mode_ro/*B*/, r4m_mode_ri/*F*/ );
				
				switch( SP_Control_F ){
					case 1:
						if( R450_Fi <= 153 ){
							R450_Fi += 2;
						}
						break;
					case 0:
						if( R450_Fi >= 73 ){
							R450_Fi -= 2;
						}
						break;
					default:
						break;
				}
				
				switch( SP_Control_R ){
					case 1:
						if( R450_Ri <= 110 ){
							R450_Ri += 2;
						}
						break;
					case 0:
						if( R450_Ri >= 80 ){
							R450_Ri -= 2;
						}
						break;
					default:
						break;
				}
			
				motor3_f( 52/*data_buff[DF_CNT_c]*/ , R450_Fo, diff_fi( R450_Fi ) );									
				motor3_r( 52/*data_buff[DF_CNT_c]*/ , diff_ro( R450_Ro ), diff_ri( R450_Ri ) );
		
			}else{
				//-----------------------------------------------------------------
				motor_mode_f( r6m_mode_fo/*F*/, r6m_mode_fi/*B*/ );
		    	motor_mode_r( r6m_mode_ro/*B*/, r6m_mode_ri/*F*/ );
				
				switch( SP_Control_F ){
					case 1:
						if( R600_Fi <= 153 ){
							R600_Fi += 2;
						}
						break;
					case 0:
						if( R600_Fi >= 89 ){
							R600_Fi -= 2;
						}
						break;
					default:
						break;
				}
				
				switch( SP_Control_R ){
					case 1:
						if( R600_Ri <= 150 ){
							R600_Ri += 2;
						}
						break;
					case 0:
						if( R600_Ri >= 100 ){
							//R600_Ri -= 2;
						}
						break;
					default:
						break;
				}
			
				motor3_f( data_buff[DF_CNT_c] , R600_Fo, diff_fi( R600_Fi ) );									
				motor3_r( data_buff[DF_CNT_c] , diff_ro( R600_Ro ), diff_ri( R600_Ri ) );
		
			}
		
		}else{
			motor_mode_f( F, F );
	    	motor_mode_r( F, F );
				
			motor3_f( data_buff[DF_CNT_s] ,100 ,100 );
			motor3_r( data_buff[DF_CNT_s], 100, 100 );
		}
}

/************************************************************************/
/* 走行中の４輪基本制御 （坂上直線）							        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void Basic_run_power_SL_ST( int angle )
{
		
	if( angle <= -3 ){
		
		motor_mode_f( F, B );
    	motor_mode_r( B, B );
			
		motor6_f( data_buff[DF_CNT_SL_ST] , diff_fi(data_buff[DF_R450_Fi]), data_buff[DF_R450_Fo] );									
		motor6_r( data_buff[DF_CNT_SL_ST] , diff_ri(data_buff[DF_R450_Ri]), diff_ro(data_buff[DF_R450_Ro]) );
		
	}else if( angle >= 3 ){
	
		motor_mode_f( B, F );
    	motor_mode_r( B, B );
			
		motor6_f( data_buff[DF_CNT_SL_ST] , data_buff[DF_R450_Fo], diff_fi(data_buff[DF_R450_Fi]) );									
		motor6_r( data_buff[DF_CNT_SL_ST] , diff_ro(data_buff[DF_R450_Ro]) ,diff_ri(data_buff[DF_R450_Ri]) );
		
	}else{
		
		if( iEncoder <= ( data_buff[DF_CNT_SL_ST] + 1 ) ) {	
		
			motor_mode_f( B, B );
    		motor_mode_r( B, B );	
				
			motor6_f( data_buff[DF_CNT_SL_ST] ,100 ,100 );
			motor6_r( data_buff[DF_CNT_SL_ST] ,100 ,100 );
	
		}else{
			
			motor_mode_f( B, B );
    		motor_mode_r( B, B );
		
			motor6_f( data_buff[DF_CNT_SL_ST] ,100 ,100 );
			motor6_r( data_buff[DF_CNT_SL_ST] ,100 ,100 );
		}
	}
}

/************************************************************************/
/* 走行中の４輪基本制御（坂下右カーブ）	JMCR2022専用			        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void Basic_run_power_SL_BT( int angle )
{
		if( angle >= 15 ){
	
			if( angle > 95 ){
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
			
				motor2_f( 30 , 0 );						
				motor2_r( 30 , 0 );
				
			}else if( angle > 70 ){
				motor_mode_f( F, F );
	    		motor_mode_r( F, B );
		
				motor2_f( ( data_buff[DF_R450_Fo] + ( 70 - angle ) ), diff_fi(data_buff[DF_R450_Fi] + ( 70 - angle ) ) );									
				motor2_r( diff_ro(data_buff[DF_R450_Ro]) ,diff_ri(data_buff[DF_R450_Ri]) );
			
			}else{
				motor_mode_f( r4m_mode_fo/*F*/, r4m_mode_fi/*F*/ );
	    		motor_mode_r( r4m_mode_ro/*B*/, r4m_mode_ri/*F*/ );
			
				motor3_f( data_buff[DF_data] , data_buff[DF_R450_Fo], diff_fi(data_buff[DF_R450_Fi]) );									
				motor3_r( data_buff[DF_data] , diff_ro(data_buff[DF_R450_Ro]) ,diff_ri(data_buff[DF_R450_Ri]) );
		
			}
		
		}else{
			motor_mode_f( F, F );
	    	motor_mode_r( F, F );
				
			motor3_f( data_buff[DF_data] ,100 ,100 );
			motor3_r( data_buff[DF_data], 100, 100 );
		}
}

/************************************************************************/
/* カーブ進入時の４輪制御 										        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void Basic_run_power_Cin( int angle )
{
			
		if( angle <= 0 ){

			if( angle < -95 ){
				motor_mode_f( F, F );
		    	motor_mode_r( B, F );
		
				motor2_f( 0 , 30 );									
				motor2_r( 0 , 30 );
				
			}else{				
				motor_mode_f( F, F );
		    	motor_mode_r( B, F );
			
				if( iEncoder >= 45 ){
					//motor3_f( data_buff[DF_CNT_c] , 0, 0 );									
					//motor3_r( data_buff[DF_CNT_c] , 0, 100 );
					motor3_f( data_buff[DF_CNT_c] , 0, 100 );									
					motor3_r( data_buff[DF_CNT_c] , 0, 0 );
					
				}else{
					//motor3_f( data_buff[DF_CNT_c] , 0, 50 );									
					//motor3_r( data_buff[DF_CNT_c] , 0, 100 );
					motor3_f( data_buff[DF_CNT_c] , 0, 100 );									
					motor3_r( data_buff[DF_CNT_c] , 0, 50 );
				}
			
			}
		
		}else{
	
			if( angle > 95 ){
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
			
				motor2_f( 30 , 0 );						
				motor2_r( 30 , 0 );
				
			}else{
				motor_mode_f( F, F );
		    	motor_mode_r( F, B );
				
				if( iEncoder >= 45 ){
					//motor3_f( data_buff[DF_CNT_c] , 0, 0 );									
					//motor3_r( data_buff[DF_CNT_c] , 100 ,0 );
					motor3_f( data_buff[DF_CNT_c] , 100, 0 );									
					motor3_r( data_buff[DF_CNT_c] , 0 ,0 );
				}else{
					//motor3_f( data_buff[DF_CNT_c] , 50, 0 );									
					//motor3_r( data_buff[DF_CNT_c] , 100 ,0 );
					motor3_f( data_buff[DF_CNT_c] , 100, 0 );									
					motor3_r( data_buff[DF_CNT_c] , 50 ,0 );
				}

		
			}
		
		}
}
	
/************************************************************************/
/* クランク進入の速度制御 										        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void CL_in_speed( void )
{
	if( iEncoder <= ( data_buff[DF_CNT_CL] + 1 ) ) {		/* スピードによる処理の分岐 */
		
			motor_mode_f( F, F );
    		motor_mode_r( F, F );	
				
			motor3_f( data_buff[DF_CNT_CL] ,50 ,50 );		/* クランク進入のスピード制御 */
			motor3_r( data_buff[DF_CNT_CL] ,50 ,50 );
	
		}else{
			
			motor_mode_f( B, B );
    		motor_mode_r( B, B );
		
			motor6_f( data_buff[DF_CNT_CL] ,80 ,80 );							/* 逆転ブレーキ */
			motor6_r( data_buff[DF_CNT_CL] ,80 ,80 );
		}
}

/************************************************************************/
/* レーンチェンジ進入の速度制御									        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void RC_in_speed( unsigned char set_mode )
{
	switch( set_mode ){
		case 0:
			if( iEncoder <= ( data_buff[DF_CNT_RC_S] + 2 ) ) {		/* スピードによる処理の分岐 */
		
				motor_mode_f( F, F );
	    		motor_mode_r( F, F );	
				
				motor3_f( data_buff[DF_CNT_RC_S] ,100 ,100 );		/* レーンチェンジ進入のスピード制御 */
				motor3_r( data_buff[DF_CNT_RC_S] ,100 ,100 );
	
			}else{
			
				motor_mode_f( B, B );
	    		motor_mode_r( B, B );
		
				motor6_f( data_buff[DF_CNT_RC_S] ,100 ,100 );		/* レーンチェンジ進入のスピード制御 */
				motor6_r( data_buff[DF_CNT_RC_S] ,100 ,100 );
		
			}
			break;
			
		case 1:
			if( iEncoder <= ( data_buff[DF_CNT_RC_C] + 2 ) ) {		/* スピードによる処理の分岐 */
		
				motor_mode_f( F, F );
	    		motor_mode_r( F, F );	
				
				motor3_f( data_buff[DF_CNT_RC_C] ,100 ,100 );		/* レーンチェンジ進入のスピード制御 */
				motor3_r( data_buff[DF_CNT_RC_C] ,100 ,100 );
	
			}else{
			
				motor_mode_f( B, B );
	    		motor_mode_r( B, B );
		
				motor6_f( data_buff[DF_CNT_RC_C] ,100 ,100 );		/* レーンチェンジ進入のスピード制御 */
				motor6_r( data_buff[DF_CNT_RC_C] ,100 ,100 );
		
			}
			break;
		
		case 2:
			if( iEncoder <= ( data_buff[DF_CNT_RC_NP] + 2 ) ) {		/* スピードによる処理の分岐 */
		
				motor_mode_f( F, F );
	    		motor_mode_r( F, F );	
				
				motor3_f( data_buff[DF_CNT_RC_NP] ,100 ,100 );		/* レーンチェンジ進入のスピード制御 */
				motor3_r( data_buff[DF_CNT_RC_NP] ,100 ,100 );
	
			}else{
			
				motor_mode_f( B, B );
	    		motor_mode_r( B, B );
		
				motor6_f( data_buff[DF_CNT_RC_NP] ,100 ,100 );		/* レーンチェンジ進入のスピード制御 */
				motor6_r( data_buff[DF_CNT_RC_NP] ,100 ,100 );
		
			}
			break;
			
		default:
			break;
	}
			
}

/************************************************************************/
/* 坂道走行中のハンドリング制御									        */
/* 引数　 なし										                    */
/*        										                        */
/************************************************************************/
void Slope_Handle( void )
{
	switch( sensor_inp(MASK11111) ){
		
		case 0x00:
					
			iSetPwm = iServoPwm * 2;
			if( iSetPwm <= -30 ){
				iSetPwm =  -30;
			}
			if( iSetPwm >= 30 ){
				iSetPwm =  30;
			}
		
		case 0x04:
		
			iSetPwm = iServoPwm / 2;
			if( iSetPwm <= -15 ){
				iSetPwm =  -15;
			}
			if( iSetPwm >= 15 ){
				iSetPwm =  15;
			}
			break;
		
		case 0x02:
		
			iSetPwm = -20;
			break;
		
		case 0x08:
		
			iSetPwm =  20;
			break;
		
		case 0x03:
		
			iSetPwm = -30;
			break;
		
		case 0x18:
		
			iSetPwm =  30;
			break;
		
		case 0x01:
		
			iSetPwm = -35;
			break;
		
		case 0x10:
		
			iSetPwm =  35;
			break;
		
		default:
			break;
	
	}
	
	servoPwmOut( iSetPwm );
			
		
}

/************************************************************************/
/* サーボ角度取得                                                       */
/* 引数　 なし                                                          */
/* 戻り値 入れ替え後の値                                                */
/************************************************************************/
int getServoAngle( void )
{
    return( AD_b_avg - iAngle0 );
}

/************************************************************************/
/* センサバー上下角度取得                                               */
/* 引数　 なし                                                          */
/* 戻り値 入れ替え後の値                                                */
/************************************************************************/
int getBarPitch( void )
{
	volatile int     ret;
	
    ret = ( (AD_SL_P) - AD_SL0 );
	
	return ( ret );
}

/************************************************************************/
/* アナログセンサ値取得                                                 */
/* 引数　 なし                                                          */
/* 戻り値 センサ値                                                      */
/************************************************************************/
int getAnalogSensor( void )
{
	volatile int    		ret;
	volatile signed int 	n;
	
	Sens_Timer ++;
		
	ret = AD_R1 - AD_L1;
	
	if( Sens_Timer >= 10 ){
		
		n = ( AD_R1 >> 2 ) - ( AD_L1 >> 2 );		
		iAD_RL_abs = iAD_RL = n - iSensor_Buff;
		if( iAD_RL_abs < 0 ){
			iAD_RL_abs = - iAD_RL_abs;
		}
		iSensor_Buff = n;
		
		n = ( AD_R1 >> 2 );		
		iAD_R = n - iSensor_Buff_R;
		iSensor_Buff_R = n;
		
		n = ( AD_L1 >> 2 );		
		iAD_L = n - iSensor_Buff_L;
		iSensor_Buff_L = n;
		
		Sens_Timer = 0;
		
	}
	
    return ret;
}

/************************************************************************/
/* モジュール名 servoControl                                            */
/* 処理概要     サーボモータ制御                                        */
/* 引数         なし                                                    */
/* 戻り値       グローバル変数 iServoPwm に代入                         */
/************************************************************************/
void servoControl( void )
{
    volatile int     	i, iRet, iP, iD, iP2, iD2;
    volatile int     	kp, kd;
	volatile int		n;
	volatile signed int	angle;
	
	angle = getServoAngle();
	
	switch( iSensorPattern ){
		
		case 0:
    		i = getAnalogSensor();              /* センサ値取得                 */
			iTurn = ( iSensorBefore - i ) << 1;
			iSensorBefore = i; 


			if( rear_up ){
				Gain = 3;
			}else{
				if( iEncoder >= 40 ){
					if( ( AD_L1 >> 2 ) <= data_buff[DF_Cin_Sens] ){
						move = 1;
					}
					if( ( AD_R1 >> 2 ) <= data_buff[DF_Cin_Sens] ){
						move = 2;
					}
				}
				switch( move ){
					case 1:
						if( ( ( AD_L1 >> 2 ) >= ( data_buff[DF_Cin_Sens] + 5 ) ) || ( iAngle >= 5 ) ){
							move = 0;
						}
						break;
					case 2:
						if( ( ( AD_R1 >> 2 ) >= ( data_buff[DF_Cin_Sens] + 5 ) ) || ( iAngle >= 5 ) ){
							move = 0;
						}
						break;
				}
				
				switch( Trace_Gain ){
					case 0:	
						Gain = 0;
						break;
					case 1:
						switch( move ){
							case 0:
								Gain = 0;
								break;
							case 1:
							case 2:
								Gain = 1;
								break;
							default:
								break;
						}
						break;
					case 2:
						Gain = 2;
						break;
				}
				switch( Gain ){
					case 0:
						kp = data_buff[DF_iPL]; 
				    	kd = data_buff[DF_iDL];
						kd = kd << 3;
						break;				
					case 1:
						kp = data_buff[DF_iP];
					    kd = data_buff[DF_iD]; 
						kd = kd << 3;
						break;
					case 2:
						kp = data_buff[DF_iPH]; 
			    		kd = data_buff[DF_iDH];
						kd = kd << 3;
						break;
					case 3:
						kp = 2;
						kd = 0;
						break;
					default:
						break;
				}
			}
			
			iP = kp * i;            /* 比例                         */
    		iD = kd * (iTurn );     /* 微分(目安はPの5～10倍)       */
	
			iRet = iP - iD;
	
    		iRet /= 128;

    		/* PWMの上限の設定 */
			if( ( ( pattern >= 20 ) && ( pattern <= 100 ) ) || ( iAngle >= -6 && iAngle <= 6 ) ){
	    		if( iRet >  95 ) iRet =  95;
	    		if( iRet < -95 ) iRet = -95;
			}else{
				if( iRet >  75 ) iRet =  75;
	    		if( iRet < -75 ) iRet = -75;
			}
			
			if( DG_sup && !C_get() ){
				switch( sensor_inp(MASK11111) ){
					case 0x10:
						iSensorPattern = 3;
						break;
					case 0x01:
						iSensorPattern = 4; 
						break;
					
					default:
						break;
				}
			}
			break;
			
		
		case 3:
			/*if( iAD_L >= 10 ){
				iRet = 20;
			}
			else */if( iAngle >= 5  || angle <= -30 ){
				iRet = DGsup_H;
			}else{
				iRet = 65;
			}
			switch( sensor_inp(MASK11111) ){
				case 0x18:
				case 0x08:
				case 0x0c:	
				case 0x04:
					iSensorPattern = 0;
					break;
				case 0x01:
					iSensorPattern = 4;
					break;
			}
			break;
		
		case 4:
			/*if( iAD_R >= 10 ){
				iRet = -20;
			}
			else */if( iAngle >= 5 || angle >= 30 ){
				iRet = DGsup_H;
				iRet = - iRet;
			}else{
				iRet = -65;
			}
			switch( sensor_inp(MASK11111) ){
				case 0x03:
				case 0x02:
				case 0x06:
				case 0x04:
					iSensorPattern = 0;
					break;
				case 0x10:
					iSensorPattern = 3;
					break;
			}
			break;
		
		case 5:		// スタート前調整用
    		i = getAnalogSensor();
			iTurn = iSensorBefore - i;
			iSensorBefore = i; 
			
			if(  iEncoder >= 40 ){
				if( ( AD_L1 >> 2 ) <= data_buff[DF_Cin_Sens] ){
					move = 1;
				}
				if( ( AD_R1 >> 2 ) <= data_buff[DF_Cin_Sens] ){
					move = 2;
				}
			}
			switch( move ){
				case 1:
					if( ( AD_L1 >> 2 ) >= ( data_buff[DF_Cin_Sens] + 5 ) ){
						move = 0;
					}
					break;
				case 2:
					if( ( AD_R1 >> 2 ) >= ( data_buff[DF_Cin_Sens] + 5 )  ){
						move = 0;
					}
					break;
			}
				
			switch( Trace_Gain ){
				case 0:						
					switch( move ){
							case 0:
								Gain = 0;
								kp = data_buff[DF_iPL]; 
					    		kd = data_buff[DF_iDL];
								kd = kd << 3;
								break;
							case 1:
							case 2:
								Gain = 1;
					    		kp = data_buff[DF_iP];
					    		kd = data_buff[DF_iD]; 
								kd = kd << 3;
								break;
							default:
								break;
						}
						break;
				
				case 2:
					Gain = 0;
					kp = data_buff[DF_iPL]; 
			    	kd = data_buff[DF_iDL];
					kd = kd << 3;
					break;
				
				case 1:
					Gain = 10;
					kp = data_buff[DF_iPH]; 
		    		kd = data_buff[DF_iDH];
					kd = kd << 3;
					break;
				
				default:
					break;
			}
			
			iP = kp * i;                        /* 比例                         */
    		iD = kd * (iTurn );     			/* 微分(目安はPの5～10倍)       */
	
			iRet = iP - iD;
	
    		iRet /= 128;

   		 /* PWMの上限の設定 */
    		if( iRet >  95 ) iRet =  95;        /* マイコンカーが安定したら     */
    		if( iRet < -95 ) iRet = -95;        /* 上限を90くらいにしてください */
		
			break;
		
		default:
			break;
			
	}
	
    iServoPwm = iRet;
}

/************************************************************************/
/* モジュール名 servoControl2                                           */
/* 処理概要     サーボモータ制御 角度指定用                             */
/* 引数         なし                                                    */
/* 戻り値       グローバル変数 iOutPwm2 に代入                          */
/************************************************************************/
void servoControl2( void )
{
    volatile int     i, j, iRet, iP, iD;

    i = iSetAngle;                      /* 設定したい角度               */
    j = getServoAngle();                /* 現在の角度                   */

    /* サーボモータ用PWM値計算 */
    iP = 6/*8*/  * (j - i);               /* 比例     */
    iD = 20/*50*/ * (iAngleBefore2 - j);   /* 微分     */
    iRet = iP - iD;
    iRet /= 2;

    /* PWMの上限の設定 */ 
    if( iRet >  98 )	iRet =  98;
    if( iRet < -98 )	iRet = -98;
    iServoPwm2 = iRet;

    iAngleBefore2 = j;
}

/************************************************************************/
/* 外輪のPWMから、内輪のPWMを割り出す　ハンドル角度は現在の値を使用     */
/* 引数　 外輪PWM                                                       */
/* 戻り値 内輪PWM                                                       */
/************************************************************************/
int diff_fi( int pwm )
{
    volatile int i, ret;

    i  = getServoAngle() / 3;           /* 1度あたりの増分で割る    */
    if( i <  0 ) i = -i;
    if( i > 45 ) i = 45;
    ret = revolution_difference_fi[i] * pwm / 100;

    return ret;
}

/************************************************************************/
/* 外輪のPWMから、内輪のPWMを割り出す　ハンドル角度は現在の値を使用     */
/* 引数　 外輪PWM                                                       */
/* 戻り値 内輪PWM                                                       */
/************************************************************************/
int diff_ro( int pwm )
{
    volatile int i, ret;

    i  = getServoAngle() / 3;           /* 1度あたりの増分で割る    */
    if( i <  0 ) i = -i;
    if( i > 45 ) i = 45;
    ret = revolution_difference_ro[i] * pwm / 100;

    return ret;
}

/************************************************************************/
/* 外輪のPWMから、内輪のPWMを割り出す　ハンドル角度は現在の値を使用     */
/* 引数　 外輪PWM                                                       */
/* 戻り値 内輪PWM                                                       */
/************************************************************************/
int diff_ri( int pwm )
{
    volatile int i, ret;

    i  = getServoAngle() / 3;           /* 1度あたりの増分で割る    */
    if( i <  0 ) i = -i;
    if( i > 45 ) i = 45;
    ret = revolution_difference_ri[i] * pwm / 100;

    return ret;
}

/************************************************************************/
/* ステアリングのパーセンテージ算出									    */
/* 引数　 なし	                                                        */
/* 戻り値 0～100				                                        */
/************************************************************************/
int str_per( void )
{
    volatile int i, ret;
	
	i  = getServoAngle();
	if(i < 0) i = -i;
	ret = 100 - (i * 100 / 135);
    return ret;
}

/************************************************************************/
/* end of file                                                          */
/************************************************************************/
