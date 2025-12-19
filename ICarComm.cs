using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading;

using RTCLib;
using COI_COMS_Controler;
using Zmp.Mv2.Communication;
using System.Runtime.InteropServices;
using COMSCtrl;


namespace COMSCtrl
{
    interface ICarComm
    {
        //制御開始
        void ControlStart(bool patlightFlag);
        //制御終了
        void ControlStop();
        //制御初期化
        void ControlReset();
        //データ要求
        void RequestData();
        //データ変換
        void ConvertData();
        //制御指令値の計算
        void CalcCommand(bool enable_lon_ctrl, bool enable_lat_ctrl);
        //制御指令値の実行
        void SetOutput(COMS_OUTPUT output);
        //接続
        void Connect(string port);
        //切断
        void Disconnect();
        //確認
        bool isOpen();
    }

    //インターフェースクラスを継承した実際の操作クラス
    //グローバル変数にももりもりアクセス
    class PLCDeviceManager : PLCDevice, ICarComm
    {

        public FeedbackCalculator FeedbackCalculator = new FeedbackCalculator();
        const float TWO_PI = (float)Math.PI * 2;

        public void ControlStart(bool patlightFlag)
        {
            // RUNモードへ
            SendCommand(PLCDevice.PLC_COMMANDS.TO_RUN_MODE);
            ReadToBuffer(); ParseBuffer();
            // 安全のためサーボオフ
            SendCommand(PLCDevice.PLC_COMMANDS.SERVO_OFF);
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_NULL);
            ReadToBuffer(); ParseBuffer();

            // da出力値が0じゃないとき0にする
            // 2014.1/27 奥田が変更 : DA出力をまとめます．
            //// ブレーキモータ
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_1, 0);
            //plc.ReadToBuffer(); plc.ParseBuffer();
            //// アクセル指令
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_2, 0, 2027);
            //plc.ReadToBuffer(); plc.ParseBuffer();
            //// ステアモータ
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_3, 0);
            //plc.ReadToBuffer(); plc.ParseBuffer();
            // 2014.1/27 奥田が変更 : DA出力をまとめます．
            SendOutput(false, false, false, false, false, 2027, 0, 0);
            ReadToBuffer(); ParseBuffer();

            // AQVU
            SendCommand(PLCDevice.PLC_COMMANDS.AQVU_START);
            ReadToBuffer(); ParseBuffer();
            // ブレーキサーボオン
            SendCommand(PLCDevice.PLC_COMMANDS.SERVO_ON);
            ReadToBuffer(); ParseBuffer();

            // 自立走行制御モードではパトライト鳴らす
            if (patlightFlag)
            {
                SendCommand(PLCDevice.PLC_COMMANDS.PATLIGHT_ON);
            }
        }

        public void ControlStop()
        {
            // 2014.1/27 奥田が変更 : DA出力をまとめます．
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_1, -540);
            //plc.ReadToBuffer(); plc.ParseBuffer();
            //System.Threading.Thread.Sleep(500);
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_2, 0, 2027);
            //plc.ReadToBuffer(); plc.ParseBuffer();

            // 2014.1/27 奥田が変更 : DA出力をまとめます．
            SendOutput(false, false, false, false, false, 2027, -540, 0);
            //System.Threading.Thread.Sleep(100);
            //plc.ReadToBuffer(); plc.ParseBuffer();

            SendCommand(PLCDevice.PLC_COMMANDS.SERVO_OFF);
            ReadToBuffer(); ParseBuffer();

            SendCommand(PLCDevice.PLC_COMMANDS.AQVU_STOP);
            ReadToBuffer(); ParseBuffer();

            // パトライトをオフ
            SendCommand(PLCDevice.PLC_COMMANDS.PATLIGHT_OFF);
        }

        public void ControlReset()
        {
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_1, 0);
            SendOutput(false, false, false, false, false, 2027, -540, 0);
        }

        public void RequestData()
        {
            if (isOpen())
            {
                // plcにデータ送信要求
                SendCommand(PLCDevice.PLC_COMMANDS.READ_AD_ALL);

                // plcのデータ受け取れてるか
                if (ReadToBuffer() == 0)
                {
                    ParseBuffer();
                    Global.cur_data.plc = data;
                }
                // 受け取れてない場合前回のデータをいれる
                else
                {
                    Global.cur_data.plc = Global.pre_data.plc;
                }
            }
        }

        public void CalcCommand(bool enable_lon_ctrl, bool enable_lat_ctrl)
        {
            COMS_OUTPUT order = Global.comsctrl.shrmem_coms_control.local_data.coms_output;

            // 走行速度，操舵角のフィードバック制御
            if (enable_lon_ctrl)
            {
                if ( order.odr_type == 1)
                {   // speed and tire angle control
                    FeedbackCalculator.CalcAccelTorque();
                }
                else if (order.odr_type == 0)
                {
                    Global.cur_data.output.DaOutAccelN = order.accel_trq;
                    Global.cur_data.output.DaOutBrakeN = order.brake_trq;
                }
            }

            if (enable_lat_ctrl)
            {
                if (order.odr_type == 1)
                {   // speed and tire angle control
                    Global.cur_data.output.tire_angle_ref = order.tire_angle_ref;
                    FeedbackCalculator.CalcSteerTorque();
                }
                else if (order.odr_type == 0)
                {
                    Global.cur_data.output.DaOutSteerN = order.steer_trq;
                }
            }

            // テストバーで操舵の角度制御を評価したい場合は以下のコメントを外す
            // ＊現状の設計でトルク制御か角度制御かを共有メモリから取得しているため
            //Feedback.CalcSteerTorque();

            // 最終的なトルクリミットをかけて制御出力をPLCへ送信
            FeedbackCalculator.LimitBrakeTorque();
            FeedbackCalculator.LimitAccelTorque();
            FeedbackCalculator.LimitSteerTorque();

            // 2014.1/27 奥田が変更 : DA出力をまとめます．
            SetBrakeMoterTorque(Global.cur_data.output.DaOutBrakeN);
            Thread.Sleep(1);
            SetAccelMoterTorque(Global.cur_data.output.DaOutAccelN);
            Thread.Sleep(1);
            SetSteerMoterTorque(Global.cur_data.output.DaOutSteerN);
            Thread.Sleep(1);
            SetOutput(order,
                Global.cur_data.output.DaOutAccelN,
                Global.cur_data.output.DaOutBrakeN,
                Global.cur_data.output.DaOutSteerN);
        }

        public void ConvertData()
        {
            // まずは単位変換
            COMSMetrics.ConvertMetrics(Global.cur_data.plc, out Global.cur_data.input);
        }

        public float lastLTire = 0;
        public float lastRTire = 0;

        public void SetOutput(COMS_OUTPUT output)
        {
            SetOutput(
                output,
                Global.cur_data.output.DaOutAccelN,
                Global.cur_data.output.DaOutBrakeN,
                Global.cur_data.output.DaOutSteerN
                );
        }

        /// <summary>
        /// ブレーキとかアクセルとかを出力する
        /// </summary>
        public void SetOutput(COMS_OUTPUT output, double accel, double brake, double steer)
        {
            double n_accel = Utility.ClipValue(accel, 0, 1);
            int accel_val = (int)(2026 + n_accel * (8720 - 2026));

            //accel_val += (Global.cur_data.step % 2 == 0) ? -1 : 1;

            double n_brake = Utility.ClipValue(brake, -0.07, 1);
            int brake_val = (int)(n_brake * 6000);

            double n_steer = Utility.ClipValue(steer, -1, 1);
            int steer_val = (int)(n_steer * 20000);

            bool winkL = (output.winkerR != 0);
            bool winkR = (output.winkerL != 0);
            bool drive   = false;
            bool reverse = false;

            if (Global.comsctrl.enable_auto_gear_change == true)
            {
                drive   = output.gearD != 0;
                reverse = output.gearR != 0;
                if (drive && reverse)
                {
                    drive = false;
                    reverse = false;
                }
            }

            // old version before 2016 dec. 2
            //SendOutput(true, winkR, winkL, drive, reverse, accel_val, brake_val, steer_val);
            
            // new version after 2016 dec. 2
            // PLC program must be updated,
            int vel_ref = (int)(output.vel_ref * 1000);
            int tire_angle_ref = (int)(output.tire_angle_ref * 1000);

            int acc_type = 1;   // 0:disable 1:torque 2:speed 3:position 
            int brk_type = 1;   // 0:disable 1:torque 2:speed 3:position 
            int tir_type = 1;   // 0:disable 1:torque 2:speed 3:position

            //int odr_type;  ///< 指令タイプ。 0 : トルク、 1 : 速度+タイヤ角 2 : 加速度＋タイヤ角
            if (output.odr_type == 0)
            {
                acc_type = 1;
                brk_type = 1;
                tir_type = 1;
            }
            else if (output.odr_type == 1 ){ 
                acc_type = 2;
                brk_type = 1;
                tir_type = 3;
            }
            else if (output.odr_type == 2) {
                acc_type = 1;
                brk_type = 1;
                tir_type = 3;
            }


            SendOutputv2(true, 0x1 | 0x2 | 0x4,
                acc_type, 0, vel_ref, accel_val, // for aceel order
                brk_type, 0, 0, brake_val,        // for brake
                tir_type, tire_angle_ref, 0, steer_val,
                winkL, winkR, drive, reverse);
            //
            //plc.SendOutput(true, winkL, winkR, drive, true, accel_val, brake_val, steer_val);
            //plc.SendOutput(true, accel_val, brake_val, steer_val);
            System.Threading.Thread.Sleep(1);
            ReadToBuffer();
            ParseBuffer();
        }

        /// <summary>
        /// ステアリングモータにトルク指令を与える．
        /// </summary>
        /// <param name="Normalized_trq">-1～1で正規化したトルク指令</param>
        public void SetSteerMoterTorque(double Normalized_trq)
        {
            Normalized_trq = Utility.ClipValue(Normalized_trq, -1, 1);
            SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_3, (int)(Normalized_trq * 20000));
            ReadToBuffer();
            ParseBuffer();
        }
        
        /// <summary>
        /// 加速用モータドライバにトルク指令を与える．
        /// </summary>
        /// <param name="Normalized_trq">-1～1で正規化したトルク指令</param>
        public void SetAccelMoterTorque(double Normalized_trq)
        {
            Normalized_trq = Utility.ClipValue(Normalized_trq, 0, 1);
            int val = (int)(2026 + Normalized_trq * (8720 - 2026));
            SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_2, 1, val);
            ReadToBuffer();
            ParseBuffer();
        }
        
        /// <summary>
        /// ブレーキモータにトルク指令を与える．
        /// </summary>
        /// <param name="Normalized_trq">-1～1で正規化したトルク指令</param>
        public void SetBrakeMoterTorque(double Normalized_trq)
        {
            // リリース時のトルクは、負に大きすぎるとワイヤが絡むので-0.07にクリップしておく
            Normalized_trq = Utility.ClipValue(Normalized_trq, -0.07, 1);
            SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_1, (int)(Normalized_trq * 6000));
            ReadToBuffer();
            ParseBuffer();
        }
        
        /*
        /// <summary>
        /// PLC制御のOff命令
        /// </summary>
        public void SetMoterTorquesOff()
        {
            // 2014.1/27 奥田が変更 : DA出力をまとめます．
            SendOutput(false, 2027, -540, 0);
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_1, 0);
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_2, 0, 2027);
            //plc.SendCommand(PLCDevice.PLC_COMMANDS.WRITE_DA_3, 0);

            ReadToBuffer();
            ParseBuffer();
        }
        */
    }

    [Serializable()]
    [StructLayout(LayoutKind.Sequential, Pack = 8, CharSet = CharSet.Ansi)]
    public struct COMSObservationStruct
    {
        public int count;
        public double globalX;
        public double globalY;
        public double globalYaw;
        public double velocity;
        public double tireAngle;
        public int step;
        public double time;

        //add Ishiguro
        public int gear;
    };

    [Serializable()]
    [StructLayout(LayoutKind.Sequential, Pack = 8, CharSet = CharSet.Ansi)]
    struct COMSControlStruct
    {
        public int count;
        public double tireAngle;
        public double velocity;

    };
   
    class ShrMemMPCControl
    {
        shared_memory_manager<COMSObservationStruct> obs = new shared_memory_manager<COMSObservationStruct>("COMS_OBSERVATION", "COMS_OBSERVATION_MUTEX");
        shared_memory_manager<COMSControlStruct> cnt = new shared_memory_manager<COMSControlStruct>("COMS_CONTROL_INPUT", "COMS_CONTROL_INPUT_MUTEX");

        public double opt_delta, opt_velocity;

        public ShrMemMPCControl()
        {
            obs.local_data.count = 0;
            cnt.local_data.count = 0;
        }

        public void Write(double x, double y, double yaw, double v, double delta, int step, double time, int gear)
        {
            obs.local_data.count++;
            obs.local_data.globalX = x;
            obs.local_data.globalY = y;
            obs.local_data.globalYaw = yaw;
            obs.local_data.velocity = v;
            obs.local_data.tireAngle = delta;
            obs.local_data.step = step;
            obs.local_data.time = time;
            obs.local_data.gear = gear;
            obs.Write();
        }

        public void Read()
        {
            cnt.Read();
            opt_delta = cnt.local_data.tireAngle;
            opt_velocity = cnt.local_data.velocity;
        }
    }


    class Mv2Manager : Mv2, ICarComm
    {
        ConstraintAsisstLibrary.ConstraintAsisst cnsAsisst = new ConstraintAsisstLibrary.ConstraintAsisst();
        RiskPotentialLibrary.RiskPotential riskPotential = new RiskPotentialLibrary.RiskPotential();
        ShrMemMPCControl shrControl = new ShrMemMPCControl();

        SoundEffector sound;

        const bool enableHMI = false;

        double yaw;
        double lastSteer = 0;
        System.Diagnostics.Stopwatch watch = new System.Diagnostics.Stopwatch();

        #region COI
        const int filSpeedCount = 5;
        double[] previous_speed = new double[filSpeedCount];
        int count = 0;
        double previous_acceleration;
        float filter_gain1 = (float)0.1; //low pass filter for acceleration
        double[] bp1 = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }; // moving average filter for brake assistance

        LightCommunication light = new LightCommunication(); // for arduino
        #endregion

        int LEDTestCount = 0;

        const float TWO_PI = (float)Math.PI * 2;
        //制御開始
        public void ControlStart(bool patlightFlag)
        {

            if (DriveData.drvMode != Mode.Program)
                SetDrvMode(Mode.Program);
            System.Threading.Thread.Sleep(1);
            if (StrData.strMode != Mode.Program)
                SetStrMode(Mode.Program);
            System.Threading.Thread.Sleep(1);
            if (StrData.strOverrideMode != OverrideMode.Disable)
                SetStrOverrideMode(OverrideMode.Disable);
            System.Threading.Thread.Sleep(1);
            if (DriveData.drvOverrideMode != OverrideMode.Disable)
                SetDrvOverrideMode(OverrideMode.Disable);
            System.Threading.Thread.Sleep(1);
            if (DriveData.drvContMode != DriveControlMode.Pedal)
                SetDrvControlMode(DriveControlMode.Pedal);
            System.Threading.Thread.Sleep(1);

            if (DriveData.drvServoState != ServoState.ServoOn)
                SetDrvServo(ServoState.ServoOn);
            System.Threading.Thread.Sleep(1);
            if (StrData.strServoState != ServoState.ServoOn)
                SetStrServo(ServoState.ServoOn);
            System.Threading.Thread.Sleep(1);

            if (StrData.strContMode != SteerControlMode.Angle)
                SetStrControlMode(SteerControlMode.Angle);

            System.Threading.Thread.Sleep(1);
            SetStrOverrideMode(OverrideMode.Disable);

            //cnsAsisst.LoadData(@"D:\DS\DsControls2014");
            //riskPotential.AddWall(0, 3.5f, 200f, 3.5f); 
            //riskPotential.AddWall(0, -3.5f, 200f, -3.5f);
            //riskPotential.AddInterSection(204f, -3.5f, 204f, 3.5f);

            //RiskPotentialLibrary.RiskPotential rp = new RiskPotentialLibrary.RiskPotential();
            ConstraintAssistStart();
        }


        void ConstraintAssistStart()
        {
            /* --------------------------------------------load the bound data ----------------------------------------------*/

            List<double> speedX = new List<double>();
            List<double> speedbound = new List<double>();
            System.IO.StreamReader sr = new System.IO.StreamReader(@"C:\Users\COMS\Desktop\ConstraintAsisst\幅\speed_gaussian_40_1.csv");
            string str = sr.ReadToEnd();

            string[] strs = str.Split('\n');
            string[] strs2;
            for (int i = 0; i < strs.Length; i++)
            {
                strs2 = strs[i].Split(',');
                if (strs[i] == "")
                    continue;

                speedX.Add(double.Parse(strs2[0]));
                speedbound.Add(double.Parse(strs2[1]));
            }

            List<double> boundX = new List<double>();
            List<double> upperbound = new List<double>();
            List<double> lowerbound = new List<double>();
            System.IO.StreamReader sr1 = new System.IO.StreamReader(@"C:\Users\COMS\Desktop\ConstraintAsisst\幅\xy_gaussian_40_1.csv");
            string str1 = sr1.ReadToEnd();

            string[] strs1 = str1.Split('\n');
            string[] strs22;
            for (int i = 0; i < strs1.Length; i++)
            {
                strs22 = strs1[i].Split(',');
                if (strs1[i] == "")
                    continue;
                boundX.Add(double.Parse(strs22[0]));
                upperbound.Add(double.Parse(strs22[2]));
                lowerbound.Add(double.Parse(strs22[1]));
            }
            int size = 0;
            size = cnsAsisst.GetBoundSize();
            cnsAsisst.LoadData(@"C:\Users\COMS\Desktop\ConstraintAsisst");
            size = cnsAsisst.GetBoundSize();
            //cnsAsisst.SetBoundSize(243);
            //cnsAsisst.SetLowerBound(riskPotential.pos, riskPotential.posMin);
            //cnsAsisst.SetLowerBound(riskPotential.pos, riskPotential.posMax);
            cnsAsisst.SetUpperBound(boundX, upperbound);
            size = cnsAsisst.GetBoundSize();
            cnsAsisst.SetLowerBound(boundX, lowerbound);
            size = cnsAsisst.GetBoundSize();
            //cnsAsisst.SetSpeedUpperBound(riskPotential.pos, riskPotential.velMax);
            cnsAsisst.SetSpeedUpperBound(speedX, speedbound);
            size = cnsAsisst.GetBoundSize();
            /* ------------------------------------------------------------------------------------------------*/

            riskPotential.AddWall(0, 3.5f, 200f, 3.5f);
            riskPotential.AddWall(0, -3.5f, 200f, -3.5f);
            riskPotential.AddInterSection(64f, -3.5f, 204f, 3.5f);

            RiskPotentialLibrary.RiskPotential rp = new RiskPotentialLibrary.RiskPotential();

            sound = new SoundEffector(@"C:\Users\COMS\Desktop\ConstraintAsisst\warning1.wav");

        }

        //制御終了
        public void ControlStop()
        {
            if (DriveData.drvMode != Mode.Manual)
                SetDrvMode(Mode.Manual);
            if (StrData.strMode != Mode.Manual)
                SetStrMode(Mode.Manual);
            if (DriveData.drvServoState != ServoState.ServoOff)
                SetDrvServo(ServoState.ServoOff);
            if (StrData.strServoState != ServoState.ServoOff)
                SetStrServo(ServoState.ServoOff);


            sound.NonActive();
        }
        //制御初期化
        public void ControlReset()
        {
            //よく分からないので実装しない
        }
        //データ要求
        public void RequestData()
        {
            //勝手に読み込むのでいらない
        }

        //データ変換
        public void ConvertData()
        {
            //Global.cur_data.input.accel_force = 0;
            //Global.cur_data.input.brake_force = 0;
            Global.cur_data.input.accel_pos = DriveData.actualStroke;
            Global.cur_data.input.brake_pos = BrkData.actualStroke;
            Global.cur_data.input.steer_speed = (StrData.actualAngle - Global.cur_data.input.steer_angle) * 100 * ((float)Math.PI / 180.0f);//制御周期が10msと仮定（非同期なので間違っている可能性が高い）
            Global.cur_data.input.steer_angle = StrData.actualAngle*((float)Math.PI/180.0f);
            Global.cur_data.input.tire_angle = Global.cur_data.input.steer_angle * Global.para.Sensor.TireAngleScale;

            //Global.cur_data.plc.L_Tire = DriveData.wheelCntRL;
            //Global.cur_data.plc.R_Tire = DriveData.wheelCntRR;

            //旧コムスの極性の違いのせいか、LとRを逆にしないとだめっぽい
            
            Global.cur_data.plc.L_Tire = (DriveData.wheelCntRR);
            Global.cur_data.plc.R_Tire = (DriveData.wheelCntRL);
            
        }
        //制御指令値の計算
        public void CalcCommand(bool enable_lon_ctrl, bool enable_lat_ctrl)
        {
            COMS_OUTPUT order = Global.comsctrl.shrmem_coms_control.local_data.coms_output;
            SetOutput(order);
            //コントローラあるので要らない
        }
        //static float lastVelcity = 0;
        //制御指令値の実行
        public void SetOutput(COMS_OUTPUT output)
        {

            if (DriveData.drvServoState != ServoState.ServoOn)
                SetDrvServo(ServoState.ServoOn);
            if (StrData.strServoState != ServoState.ServoOn)
                SetStrServo(ServoState.ServoOn);
            //距離の差と時間差から速度計算用

            Global.vc.current_x = Global.cur_data.localization.x;
            Global.vc.current_y = Global.cur_data.localization.y;
            Global.vc.m = Global.cur_data.step;
            Global.vc.current_time = Global.cur_data.time;
            Global.vc.V_all = 0;

            if (Global.vc.m == 1)
            {
                Global.vc.v_1 = 0;
                Global.vc.n = 40;
                Global.vc.V = new double[Global.vc.n];
            }
            else
            {
                Global.vc.v_1 = Math.Sqrt((Global.vc.current_x - Global.vc.pre_x) * (Global.vc.current_x - Global.vc.pre_x) + (Global.vc.current_y - Global.vc.pre_y) * (Global.vc.current_y - Global.vc.pre_y)) / (Global.vc.current_time - Global.vc.pre_time);
            }

            Global.vc.V[Global.vc.m % Global.vc.n] = Global.vc.v_1;

            if (Global.vc.m <= Global.vc.n)
            {
                for (int i = 0; i < Global.vc.m; i++)
                {
                    Global.vc.V_all += Global.vc.V[i];
                }
                Global.vc.velocity_coms = Global.vc.V_all / Global.vc.m;
            }
            else
            {
                for (int i = 0; i < Global.vc.n; i++)
                {
                    Global.vc.V_all += Global.vc.V[i];
                }
                Global.vc.velocity_coms = Global.vc.V_all / Global.vc.n;
            }

            Global.cur_data.output.DaOutAccelN = (float)Global.vc.velocity_coms;
            Global.cur_data.output.DaOutBrakeN = (float)Global.vc.v_1;

            if (Global.comsctrl.enable_auto_gear_change == true)
            {
                if (Global.cur_data.output.gear == 0)
                {
                    if (DriveData.targetShift != ShiftPosition.N)
                        SetDrvShiftPos(ShiftPosition.N);
                }
                else if (Global.cur_data.output.gear == 1)
                {
                    if (DriveData.targetShift != ShiftPosition.D)
                        SetDrvShiftPos(ShiftPosition.D);
                }
                else
                {
                    if (DriveData.targetShift != ShiftPosition.R)
                        SetDrvShiftPos(ShiftPosition.R);
                }
            }
            
            output.odr_type = 5;

            ///< 指令タイプ。 0 : トルク、 1 : 速度+タイヤ角 2 : 加速度＋タイヤ角
            if (output.odr_type == 0)//トルク制御できないから無視
            {
                count++;

                Global.obj.x = 40f;
                Global.obj.y = 2f;


                riskPotential.CleardParticipant();
                // riskPotential.SetSubvalue(9);
                riskPotential.AddParticipant(RiskPotentialLibrary.RiskPotential.TP_Vehicle, (float)Global.obj.x, (float)Global.obj.y, 0, 0, 4.8f, 1.94f);
                //riskPotential.AddParticipant()
                //iskPotential.SearchBound();

                #region testReadFile

                ///////////////////////////////////////////////////////////////////////////////////////////////////////// keji

                //List<double> speedX = new List<double>();
                //List<double> speedbound = new List<double>();
                //System.IO.StreamReader sr = new System.IO.StreamReader(@"C:\Users\COI\Desktop\ConstraintAsisst\speed_strong23.csv");
                //string str = sr.ReadToEnd();

                //string[] strs = str.Split('\n');
                //string[] strs2;
                //for (int i = 0; i < strs.Length; i++)
                //{
                //    strs2 = strs[i].Split(',');
                //    if (strs[i] == "")
                //        continue;

                //    speedX.Add(double.Parse(strs2[0]));
                //    speedbound.Add(double.Parse(strs2[1]));
                //}

                //List<double> boundX = new List<double>();
                //List<double> upperbound = new List<double>();
                //List<double> lowerbound = new List<double>();
                //System.IO.StreamReader sr1 = new System.IO.StreamReader(@"C:\Users\COI\Desktop\ConstraintAsisst\line_strong05_test.csv");
                //string str1 = sr.ReadToEnd();

                //string[] strs1 = str.Split('\n');
                //string[] strs22;
                //for (int i = 0; i < strs.Length; i++)
                //{
                //    strs22 = strs1[i].Split(',');
                //    if (strs1[i] == "")
                //        continue;
                //    boundX.Add(double.Parse(strs22[0]));
                //    upperbound.Add(double.Parse(strs22[1]));
                //    lowerbound.Add(double.Parse(strs22[2]));
                //}



                ////cnsAsisst.SetLowerBound(riskPotential.pos, riskPotential.posMin);
                ////cnsAsisst.SetLowerBound(riskPotential.pos, riskPotential.posMax);
                //cnsAsisst.SetUpperBound(boundX, upperbound);
                //cnsAsisst.SetUpperBound(boundX, lowerbound);
                ////cnsAsisst.SetSpeedUpperBound(riskPotential.pos, riskPotential.velMax);
                //cnsAsisst.SetSpeedUpperBound(speedX, speedbound);



                ///////////////////////////////////////////////////////////////////////////////////////////////////////  keji

                #endregion

                //const double angle = Math.PI / 2; ;
                //double x = Global.cur_data.localization.x * Math.Cos(angle) + Global.cur_data.localization.y * Math.Sin(angle);
                //double y = Global.cur_data.localization.y * Math.Cos(angle) - Global.cur_data.localization.x * Math.Sin(angle)+1;

                double x = Global.cur_data.localization.x;
                double y = Global.cur_data.localization.y;

                double current_speed = DriveData.actualVeloc;//Global.vc.velocity_coms; // speed from CAN
                //filtered_speed = filter_gain2 * current_speed + (1 - filter_gain2) * previous_speed;
                //previous_speed = filtered_speed;
                double filtered_speed = 0;
                previous_speed[count % filSpeedCount] = current_speed;
                for (int i = 0; i < filSpeedCount; i++)
                {
                    filtered_speed += previous_speed[i];
                }
                filtered_speed /= filSpeedCount;
                filtered_speed /= 3.6;
                //

                #region TTC

                // added by keji
                /*

                double tto = (Global.obj.x - x) / (DriveData.actualVeloc * Math.Cos(Global.cur_data.localization.yaw) / 3.6);   // rough time to obstacle
                
                double ttw1 = (3.5 - y) / (DriveData.actualVeloc * Math.Sin(Global.cur_data.localization.yaw) / 3.6);      // rough time to wall
                double ttw2 = (-3.5 - y) / (DriveData.actualVeloc * Math.Sin(Global.cur_data.localization.yaw) / 3.6);
                double ttw ;

                if (ttw1 * ttw2 < 0)
                {
                    ttw = Math.Max(ttw1, ttw2) ;}
                else { ttw = 0; }


                double ttc;

                if ((Global.obj.x - x) > 0)
                {
                    ttc = Math.Min(tto, ttw);    // rough time to collision
                }
                else {
                    ttc = ttw;
                }

                // k*exp(-ttc)*...
                 */
                #endregion

                yaw = Global.cur_data.localization.yaw ;


                //ステア支援
                cnsAsisst.CalcSteer(x, y, filtered_speed, Global.cur_data.localization.yaw);

                //cnsAsisst.CalcSteer(x, y, 5, yaw);
                //cnsAsisst.CalcSteer(x, y, Global.cur_data.localization.velocity, Global.cur_data.localization.yaw);
                double steering = -Global.cur_data.input.steer_angle;
                //cnsAsisst.WriteShrMem(steering);
                Global.cur_data.assist.steering = steering;
                //steering *= (Math.PI / 180);

                //watch.Stop();
                const double GAP = Math.PI / 18 * 4.5;
                const float MAX_TORQU = 0.3f;
                double theta_dot = (steering - lastSteer) / ((double)watch.ElapsedMilliseconds / 1000);
                double c = 0.01;//0.0001;
                float targetTorque = 0;

                cnsAsisst.WriteShrMem(-steering / Math.PI * 180);

                #region testControl

                /*

                if (cnsAsisst.theta_max[0] + GAP < -steering)
                {
                    // //SetStrTargetTorque(MAX_TORQU);
                    if (cnsAsisst.theta_max[0] < -steering)
                        targetTorque = MAX_TORQU;
                    else
                    targetTorque = -(float)(MAX_TORQU * (cnsAsisst.theta_max[0] - steering) / GAP - c * v);   // within the GAP
                           
                }
                else if (cnsAsisst.theta_min[0] - GAP > -steering)
                {
                    // //SetStrTargetTorque(-MAX_TORQU);
                    if (cnsAsisst.theta_min[0] > -steering)
                        targetTorque = -MAX_TORQU;
                    else
                        targetTorque = -(float)(MAX_TORQU * (cnsAsisst.theta_min[0] - steering) / GAP - c * v);    // within the GAP
                }

                 */

                #endregion

                //トルク計算
                if (cnsAsisst.theta_max[0] < steering)
                {

                    targetTorque = -(float)(MAX_TORQU * (cnsAsisst.theta_max[0] - steering) / GAP - c * theta_dot);

                }
                else if (cnsAsisst.theta_min[0] > steering)
                {

                    targetTorque = -(float)(MAX_TORQU * (cnsAsisst.theta_min[0] - steering) / GAP - c * theta_dot);

                }


                Global.cur_data.assist.param1 = cnsAsisst.theta_max[0];
                Global.cur_data.assist.param2 = cnsAsisst.theta_min[0];
                Global.cur_data.assist.param3 = targetTorque;



                if (targetTorque > MAX_TORQU)
                {
                    targetTorque = MAX_TORQU;
                }
                else if (targetTorque < -MAX_TORQU)
                {
                    targetTorque = -MAX_TORQU;

                }


                SetStrTargetTorque(targetTorque);
                lastSteer = steering;


                // the brake assistance by braking pedal

                Global.cur_data.output.DaOutSteerN = targetTorque;

                Global.cur_data.output.DaOutAccelN = DriveData.inputStroke;


                //ブレーキ支援

                float bp = 0;

                cnsAsisst.CalcBrake(x, y, filtered_speed);
                //cnsAsisst.CalcBrake(x, y, 12);
                //cnsAsisst.CalcBrake(0.04476862, 0.1906434, 0);

                Global.cur_data.assist.param4 = cnsAsisst.acceleration; // the upper bound of acceleration

                double current_acceleration = Global.comsctrl.gpsrt.last_received.AccelX - 0.352;// -0.352; // AccelX from GPS
                double filtered_acceleration = filter_gain1 * current_acceleration + (1 - filter_gain1) * previous_acceleration;
                previous_acceleration = filtered_acceleration;

                Global.cur_data.assist.param5 = filtered_acceleration;
                Global.cur_data.assist.param6 = filtered_speed;
                //Global.cur_data.assist.param6 = Global.cur_data.odometry.vel_filtered;
                Global.cur_data.assist.param7 = current_acceleration;

                //Global.cur_data.assist.AccX = Global.comsctrl.gpsrt.last_received.AccelX;
                //Global.cur_data.assist.AccY = Global.comsctrl.gpsrt.last_received.AccelY;
                //Global.cur_data.assist.AccZ = Global.comsctrl.gpsrt.last_received.AccelZ;

                //Console.WriteLine("Accel: {0}\t", current_acceleration);

                const double BrakeMax = 0.7;

                //ブレーキ量（移動平均で平滑化含む）
                if (cnsAsisst.acceleration < filtered_acceleration)
                {
                    //bp = 0.2f;
                    bp = -(float)(0.5 * (cnsAsisst.acceleration - filtered_acceleration));

                }

                if (bp < 0.05)
                {
                    bp = 0;
                }
                else if (bp > BrakeMax)
                {
                    bp = (float)BrakeMax; ;

                }

                for (int i = 0; i < 10; i++)
                {

                    if (i == 9) { bp1[i] = bp; }
                    else { bp1[i] = bp1[i + 1]; }

                }

                double bp2 = 0;

                for (int i = 0; i < 10; i++)
                {

                    bp2 += bp1[i];

                }

                bp = (float)(bp2 / 10);

                //cnsAsisst.WriteShrMem(bp, filtered_acceleration);

                Global.cur_data.assist.assist_brake = bp;
                //ブレーキ支援時はアクセルを切る，支援なし時はペダルを入れて通常操作
                if (bp > 0.05)
                {
                    SetBrkPedal(bp);
                    SetDrvPedal(0);
                }
                else
                {
                    SetBrkPedal(0);
                    SetDrvPedal(DriveData.inputStroke * 2.5f);//2.5fはマジックパラメータ
                }

                if (enableHMI)
                {

                    /*------------------------------------ LEDTEST --------------------------------*/
                    if (LEDTestCount < 300)
                    {

                        LEDTestCount++;
                        if (LEDTestCount < 50)
                        {
                            light.SelectLine(1);
                            System.Diagnostics.Debug.WriteLine("1");
                        }
                        else if (LEDTestCount < 100)
                        {
                            light.SelectLine(2);
                            System.Diagnostics.Debug.WriteLine("2");
                        }
                        else if (LEDTestCount < 150)
                        {
                            light.SelectLine(3);
                        }
                        else if (LEDTestCount < 200)
                        {
                            light.SelectLine(4);
                        }
                        else if (LEDTestCount < 250)
                        {
                            light.SelectLine(5);
                        }
                        else
                        {
                            light.SelectLine(0);
                        }
                        return;
                    }
                    //const double constGap = 0.6;
                    int warning;



                    if ((cnsAsisst.acceleration - 0.05) < filtered_acceleration) // high priority for brake warning
                    {


                        if ((cnsAsisst.theta_max[0] - 0.15) < steering)
                        {
                            sound.Active();
                            light.SelectLine(5); // right red
                            warning = 5;

                        }
                        else if ((cnsAsisst.theta_min[0] + 0.15) > steering)
                        {
                            sound.Active();
                            light.SelectLine(3); //left red
                            warning = 3;

                        }
                        else
                        {
                            sound.Active();
                            light.SelectLine(1); //red
                            warning = 1;
                        }

                    }
                    else
                    {

                        if ((cnsAsisst.theta_max[0] - 0.15) < steering)
                        {
                            sound.Active();
                            light.SelectLine(4); //right green
                            warning = 4;

                        }
                        else if ((cnsAsisst.theta_min[0] + 0.15) > steering)
                        {
                            sound.Active();
                            light.SelectLine(2); //right left
                            warning = 2;

                        }
                        else
                        {
                            sound.NonActive();
                            light.SelectLine(0); //green
                            warning = 0;

                        }

                    }


                    Global.cur_data.assist.param8 = warning;
                }
                /*      -------------------------------------------------------------     */



                watch.Restart();
            }
            else if (output.odr_type == 1)
            {
                SetDrvVelocity(Global.cur_data.output.vel_ref);
                float tire = Global.cur_data.output.tire_angle_ref / Global.para.Sensor.TireAngleScale / ((float)Math.PI / 180.0f);
                SetStrTargetPosition(tire);
            }
            else if (output.odr_type == 2)
            {
                //加速度指令はできないから無視
            }
            else if (output.odr_type == 3)//ステアトルク指令
            {


                SetStrTargetTorque(Global.cur_data.output.DaOutSteerN);
            }
            else if (output.odr_type == 4)
            {
                //float tire = Global.cur_data.output.tire_angle_ref / Global.para.Sensor.TireAngleScale / ((float)Math.PI / 180.0f);

                //ステアトルク指令
                SetStrTargetPosition(Global.cur_data.output.tire_angle_ref / Global.para.Sensor.TireAngleScale / (float)Math.PI * 180.0f);
            }else if(output.odr_type == 5)
            {
                double vel = Global.vc.velocity_coms <= 1 ? 1 : Global.vc.velocity_coms;
                shrControl.Write(Global.cur_data.localization.x, Global.cur_data.localization.y, Global.cur_data.localization.yaw,
                    vel, Global.cur_data.input.steer_angle, Global.cur_data.step, Global.cur_data.time,Global.cur_data.output.gear);
                shrControl.Read();

                //SetDrvVelocity(13f-6.85f);
                //float vel2 = (float)shrControl.opt_velocity - 6.85f;
                float vel2 = (float)shrControl.opt_velocity*3.6f;
                vel2 = vel2 <= 7 ? 7 : vel2;
                //SetDrvVelocity(vel2 - 6.85f);
                SetDrvVelocity(0f);

                //if(shrControl.opt_delta == 0)
                //{
                //    if(lastSteer != 0)
                //    {
                //        shrControl.opt_delta = lastSteer;
                //    }
                //}
                //lastSteer = shrControl.opt_delta;

                SetStrTargetPosition((float)shrControl.opt_delta);

                Global.cur_data.output.vel_ref = vel2;
                Global.cur_data.output.DaOutSteerN = (float)shrControl.opt_delta;
                //SetStrTargetPosition(30);
                //SetDrvVelocity(5);
            }

            Global.vc.pre_x = Global.cur_data.localization.x;
            Global.vc.pre_y = Global.cur_data.localization.y;
            Global.vc.pre_time = Global.cur_data.time;
            ////以下バックしたいとき用
            ////制御フラグがないので、速度制御+タイヤ角度制御
            ////ただし、バック時の動作がおかしいのでペダル位置制御を用いて、車速制御する
            //if (DriveData.drvContMode != DriveControlMode.Pedal)
            //    SetDrvControlMode(DriveControlMode.Velocity);
            //if (StrData.strContMode != SteerControlMode.Angle)
            //    SetStrControlMode(SteerControlMode.Angle);
            //float vel;
            //if (DriveData.actualVeloc < 0)
            //    vel = Global.cur_data.output.vel_ref + DriveData.actualVeloc;
            //else 
            //    vel = Global.cur_data.output.vel_ref - DriveData.actualVeloc;
            //if (DriveData.actualShift == ShiftPosition.R && Global.cur_data.output.vel_ref >= 2)
            //{
            //    if (vel > 0)
            //        vel = -vel;
            //}
            //float brake, accel;
            //if (Global.cur_data.output.vel_ref == 0)//止まりたいとき
            //{
            //    brake = 0.8f;
            //    accel = 0.0f;
            //}
            //else if (vel > 0)//加速したいとき
            //{
            //    brake = 0.0f;
            //    accel = 0.08f * vel - 0.1f*(DriveData.actualVeloc - lastVelcity);
            //    if(DriveData.actualVeloc == 0 && lastVelcity == 0)
            //        accel += 0.1f;
            //}
            //else //減速したいとき
            //{
            //    accel = 0;
            //    if (vel < -1)
            //    {
            //        brake = 0.7f + 0.1f* vel;
            //    }
            //    else
            //    {
            //        brake = 0.7f * vel;
            //    }

            //}

            //lastVelcity = DriveData.actualVeloc;

            //if (DriveData.targetStroke != accel)
            //    SetDrvPedal(accel);
            //if (BrkData.targetStroke != brake)
            //    SetBrkPedal(brake);

            ////if (DriveData.targetVeloc != vel)
            ////    SetDrvVelocity(vel);
            //float tireAngle = Global.cur_data.output.tire_angle_ref / Global.para.Sensor.TireAngleScale / ((float)Math.PI / 180.0f);
            //if (StrData.targetAngle != tireAngle)
            //    SetStrTargetPosition(tireAngle);
        }
        //接続
        public void Connect(string port)
        {
            Port1_Open();
            if (Port1_IsOpened == false)
            {
                System.Windows.Forms.MessageBox.Show("CAN port1を開けませんでした");
                return;
            }
            Port2_Open();
            if (Port1_IsOpened == false)
            {
                System.Windows.Forms.MessageBox.Show("CAN port2を開けませんでした");
                return;
            }
            open = true;
        }
        //切断
        public void Disconnect()
        {
            Port1_Close();
            Port2_Close();
            open = false;
        }
        bool open = false;
        //確認
        public bool isOpen() 
        {
            return open;
        }
    }


    class LightCommunication
    {
        private System.IO.Ports.SerialPort serial;
        string recievedData;
        public int lineCount = 0;
        List<LightLine> lines = new List<LightLine>();
        bool isOpened;

        public LightCommunication(string port = "COM4")
        {
            try
            {
                serial = new System.IO.Ports.SerialPort();

                serial.PortName = port;
                serial.BaudRate = 9600;
                serial.Open();
                serial.DataReceived += (object sender, System.IO.Ports.SerialDataReceivedEventArgs e) =>
                {
                    recievedData += serial.ReadExisting(); // ポートから文字列を受信する
                };
                isOpened = true;
                SendData("Clear");
                RecieveWait();
                System.Threading.Thread.Sleep(10);

                CreateLine();

                SendData("Size");
                RecieveWait();


                lineCount = int.Parse(recievedData.Substring(3, recievedData.Length - 3));

            }
            catch
            {
                isOpened = false;
            }
        }

        public void CreateLine()   // for arduino
        {
            LightLine line = new LightLine();//num0
            line.DeltaT = 99;
            line.isForward = true;
            //line.line.Add(new rgb(0, 100, 100));
            line.line.Add(new rgb(0, 0, 255));
            line.line.Add(new rgb(0, 0, 255));
            line.line.Add(new rgb(0, 0, 255));
            lines.Add(line);


            line = new LightLine();//num01
            line.DeltaT = 99;
            line.isForward = true;
            //line.line.Add(new rgb(0, 100, 100));
            line.line.Add(new rgb(255, 0, 0));
            line.line.Add(new rgb(255, 0, 0));
            line.line.Add(new rgb(255, 0, 0));
            lines.Add(line);

            line = new LightLine();//num02
            line.DeltaT = 10;
            line.isForward = true;
            //line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(0, 30, 0));
            line.line.Add(new rgb(0, 30, 0));
            line.line.Add(new rgb(0, 90, 0));
            line.line.Add(new rgb(0, 90, 0));
            line.line.Add(new rgb(0, 150, 0));
            line.line.Add(new rgb(0, 150, 0));
            line.line.Add(new rgb(0, 255, 0));
            line.line.Add(new rgb(0, 255, 0));
            lines.Add(line);

            line = new LightLine();//num03
            line.DeltaT = 10;
            line.isForward = true;
            //line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(30, 0, 0));
            line.line.Add(new rgb(30, 0, 0));
            line.line.Add(new rgb(90, 0, 0));
            line.line.Add(new rgb(90, 0, 0));
            line.line.Add(new rgb(150, 0, 0));
            line.line.Add(new rgb(150, 0, 0));
            line.line.Add(new rgb(255, 0, 0));
            line.line.Add(new rgb(255, 0, 0));
            lines.Add(line);

            line = new LightLine();//num04
            line.DeltaT = 10;
            line.isForward = false;
            //line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(0, 30, 0));
            line.line.Add(new rgb(0, 30, 0));
            line.line.Add(new rgb(0, 90, 0));
            line.line.Add(new rgb(0, 90, 0));
            line.line.Add(new rgb(0, 150, 0));
            line.line.Add(new rgb(0, 150, 0));
            line.line.Add(new rgb(0, 255, 0));
            line.line.Add(new rgb(0, 255, 0));
            lines.Add(line);

            line = new LightLine();//num05
            line.DeltaT = 10;
            line.isForward = false;
            //line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(0, 0, 0));
            line.line.Add(new rgb(30, 0, 0));
            line.line.Add(new rgb(30, 0, 0));
            line.line.Add(new rgb(90, 0, 0));
            line.line.Add(new rgb(90, 0, 0));
            line.line.Add(new rgb(150, 0, 0));
            line.line.Add(new rgb(150, 0, 0));
            line.line.Add(new rgb(255, 0, 0));
            line.line.Add(new rgb(255, 0, 0));
            lines.Add(line);


            //line = new LightLine();//num1
            //line.DeltaT = 10;
            //line.isForward = true;
            ////line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(30, 30, 0));
            //line.line.Add(new rgb(30, 30, 0));
            //line.line.Add(new rgb(90, 90, 0));
            //line.line.Add(new rgb(90, 90, 0));
            //line.line.Add(new rgb(150, 150, 0));
            //line.line.Add(new rgb(150, 150, 0));
            //line.line.Add(new rgb(200, 200, 0));
            //line.line.Add(new rgb(200, 200, 0));
            //lines.Add(line);

            //line = new LightLine();//num2
            //line.DeltaT = 5;
            //line.isForward = true;
            //line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(30, 0, 0));
            //line.line.Add(new rgb(60, 0, 0));
            //line.line.Add(new rgb(90, 0, 0));
            //line.line.Add(new rgb(120, 0, 0));
            //line.line.Add(new rgb(180, 0, 0));
            //line.line.Add(new rgb(240, 0, 0));
            //lines.Add(line);

            //line = new LightLine();//num3
            //line.DeltaT = 10;
            //line.isForward = false;
            ////line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(30, 30, 0));
            //line.line.Add(new rgb(30, 30, 0));
            //line.line.Add(new rgb(90, 90, 0));
            //line.line.Add(new rgb(90, 90, 0));
            //line.line.Add(new rgb(150, 150, 0));
            //line.line.Add(new rgb(150, 150, 0));
            //line.line.Add(new rgb(200, 200, 0));
            //line.line.Add(new rgb(200, 200, 0));
            //lines.Add(line);

            //line = new LightLine();//num04
            //line.DeltaT = 5;
            //line.isForward = false;
            //line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(0, 0, 0));
            //line.line.Add(new rgb(30, 0, 0));
            //line.line.Add(new rgb(60, 0, 0));
            //line.line.Add(new rgb(90, 0, 0));
            //line.line.Add(new rgb(120, 0, 0));
            //line.line.Add(new rgb(180, 0, 0));
            //line.line.Add(new rgb(240, 0, 0));
            //lines.Add(line);



            for (int i = 0; i < lines.Count; i++)
            {
                if (i <= lineCount)
                {
                    AddLine(lines[i], (uint)i);
                    RecieveWait();
                }
            }
        }

        public void SelectLine(int num)
        {
            SendData("Sel" + num.ToString("00"));
            //RecieveWait();
        }

        public void AddLine(LightLine line, uint count)
        {


            SendData(line.ToString(count));
            RecieveWait();
            if (recievedData == "AddLine" + lineCount)
                lineCount++;
        }

        void SendData(string str)
        {
            recievedData = "";
            if (isOpened)
                serial.Write(str);
        }

        void RecieveWait()
        {
            if (!isOpened)
                return;


            for (int i = 0; i < 1000; i++)
            {
                if (recievedData != "")
                {
                    if (recievedData[0] == 'F')
                    {
                        if (recievedData.Length >= 12)
                            break;
                    }
                    else if (recievedData[0] == 'A')
                    {
                        if (recievedData.Length >= 8)
                            break;
                    }
                    else if (recievedData[0] == 'S')
                    {
                        if (recievedData.Length >= 7)
                            break;
                    }
                    else if (recievedData[0] == 'C')
                    {
                        if (recievedData.Length >= 8)
                            break;
                    }
                    else if (recievedData[0] == 'N')
                    {
                        if (recievedData.Length >= 4)
                            break;
                    }
                }
                System.Threading.Thread.Sleep(1);
            }
        }

    }

    class LightLine
    {
        public List<rgb> line = new List<rgb>();
        public bool isForward;
        uint deltaT;
        public uint DeltaT
        {
            set
            {
                deltaT = value;
                if (value > 100)
                    throw new Exception("deltaT is needed to be smaller than 100");

            }

            get { return deltaT; }
        }

        public string ToString(uint number)
        {
            if (number > 100)
                throw new Exception("number is needed to be smaller than 100");

            string str = "Line";
            str += number.ToString("00");
            str += "Time";
            str += deltaT.ToString("00");
            str += "Dir";
            if (isForward)
                str += "01";
            else
                str += "-1";
            str += "Num";
            str += line.Count.ToString("000");
            str += "Color";
            for (int i = 0; i < line.Count; i++)
            {
                str += line[i].R.ToString("X2");
                str += line[i].G.ToString("X2");
                str += line[i].B.ToString("X2");
                if (i < line.Count - 1)
                    str += "-";
            }


            return str;
        }
    }

    class rgb
    {
        uint r, g, b;
        public uint R
        {
            set
            {
                if (value > 255)
                    throw new Exception("R is needed to be smaller than 255");
                r = value;
            }
            get { return r; }
        }
        public uint G
        {
            set
            {
                if (value > 255)
                    throw new Exception("G is needed to be smaller than 255");
                g = value;
            }
            get { return g; }
        }
        public uint B
        {
            set
            {
                if (value > 255)
                    throw new Exception("B is needed to be smaller than 255");
                b = value;
            }
            get { return b; }
        }
        public rgb(uint r, uint g, uint b)
        {
            this.r = r; this.g = g; this.b = b;
        }
    }

    
    class SoundEffector
    {
        private System.Media.SoundPlayer player;
        private System.Timers.Timer timer;
        private bool soundFlag;
        private bool isActive = false;

        public SoundEffector(string path, int soundVolume = 100)
        {
            try
            {
                timer = new System.Timers.Timer();
                timer.Elapsed += new System.Timers.ElapsedEventHandler(PlaySound);
                timer.Interval = 500;
                var stream = new WaveStream(System.IO.File.OpenRead(path));
                stream.Volume = soundVolume;
                player = new System.Media.SoundPlayer(stream);
                soundFlag = false;
                isActive = true;
            }
            catch
            {
                return;
            }
        }

        public void SetInterval(double time)
        {
            timer.Interval = time;
        }

        public void Start()
        {
            //PlaySound();
            timer.Start();
        }

        public void Stop()
        {
            timer.Stop();
        }

        public void OneShotPlay()
        {
            player.Stop();//とりあえず止める
            player.Play();
        }

        public void Active()
        {
            if (isActive)
                if (soundFlag == false)
                {
                    soundFlag = true;
                    player.Play();
                    Start();
                }
        }

        public void NonActive()
        {
            if (isActive)
                if (soundFlag == true)
                {
                    soundFlag = false;
                    Stop();
                }
        }

        private void PlaySound(object obj, System.Timers.ElapsedEventArgs e)
        {
            PlaySound();
        }

        private void PlaySound()
        {
            player.Stop();//とりあえず止める
            player.Play();
        }
    }

    class WaveStream : System.IO.Stream
    {
        public override bool CanSeek
        {
            // シークはサポートしない
            get { return false; }
        }

        public override bool CanRead
        {
            get { return !IsClosed; }
        }

        public override bool CanWrite
        {
            // 書き込みはサポートしない
            get { return false; }
        }

        private bool IsClosed
        {
            get { return reader == null; }
        }

        public override long Position
        {
            get { CheckDisposed(); throw new NotSupportedException(); }
            set { CheckDisposed(); throw new NotSupportedException(); }
        }

        public override long Length
        {
            get { CheckDisposed(); throw new NotSupportedException(); }
        }

        public int Volume
        {
            get { CheckDisposed(); return volume; }
            set
            {
                CheckDisposed();

                if (value < 0 || MaxVolume < value)
                    throw new ArgumentOutOfRangeException("Volume",
                                                          value,
                                                          string.Format("0から{0}の範囲の値を指定してください", MaxVolume));

                volume = value;
            }
        }

        public WaveStream(System.IO.Stream baseStream)
        {
            if (baseStream == null)
                throw new ArgumentNullException("baseStream");
            if (!baseStream.CanRead)
                throw new ArgumentException("読み込み可能なストリームを指定してください", "baseStream");

            this.reader = new System.IO.BinaryReader(baseStream);

            ReadHeader();
        }

        public override void Close()
        {
            if (reader != null)
            {
                reader.Close();
                reader = null;
            }
        }

        // dataチャンクまでのヘッダブロックの内容をバッファに読み込んでおく
        // WAVEFORMAT等のヘッダ内容のチェックは省略
        private void ReadHeader()
        {
            using (var headerStream = new System.IO.MemoryStream())
            {
                var writer = new System.IO.BinaryWriter(headerStream);

                // RIFFヘッダ
                var riffHeader = reader.ReadBytes(12);

                writer.Write(riffHeader);

                // dataチャンクまでの内容をwriterに書き写す
                for (; ; )
                {
                    var chunkHeader = reader.ReadBytes(8);

                    writer.Write(chunkHeader);

                    var fourcc = BitConverter.ToInt32(chunkHeader, 0);
                    var size = BitConverter.ToInt32(chunkHeader, 4);

                    if (fourcc == 0x61746164) // 'data'
                        break;

                    writer.Write(reader.ReadBytes(size));
                }

                writer.Close();

                header = headerStream.ToArray();
            }
        }

        public override int Read(byte[] buffer, int offset, int count)
        {
            CheckDisposed();

            if (buffer == null)
                throw new ArgumentNullException("buffer");
            if (offset < 0)
                throw new ArgumentOutOfRangeException("offset", offset, "0以上の値を指定してください");
            if (count < 0)
                throw new ArgumentOutOfRangeException("count", count, "0以上の値を指定してください");
            if (buffer.Length - count < offset)
                throw new ArgumentException("配列の範囲を超えてアクセスしようとしました", "offset");

            if (header == null)
            {
                // dataチャンクの読み込み
                // WAVEサンプルを読み込み、音量を適用して返す
                // ストリームは16ビット(1サンプル2バイト)と仮定

                // countバイト以下となるよう読み込むサンプル数を決定する
                var samplesToRead = count / 2;
                var bytesToRead = samplesToRead * 2;
                var len = reader.Read(buffer, offset, bytesToRead);

                if (len == 0)
                    return 0; // 終端まで読み込んだ

                // 読み込んだサンプル1つずつにボリュームを適用する
                for (var sample = 0; sample < samplesToRead; sample++)
                {
                    short s = (short)(buffer[offset] | (buffer[offset + 1] << 8));

                    s = (short)(((int)s * volume) / MaxVolume);

                    buffer[offset] = (byte)(s & 0xff);
                    buffer[offset + 1] = (byte)((s >> 8) & 0xff);

                    offset += 2;
                }

                return len;
            }
            else
            {
                // ヘッダブロックの読み込み
                // バッファに読み込んでおいた内容をそのままコピーする
                var bytesToRead = Math.Min(header.Length - headerOffset, count);

                Buffer.BlockCopy(header, headerOffset, buffer, offset, bytesToRead);

                headerOffset += bytesToRead;

                if (headerOffset == header.Length)
                    // ヘッダブロックを全て読み込んだ
                    // (不要になったヘッダのバッファを解放し、以降はdataチャンクの読み込みに移る)
                    header = null;

                return bytesToRead;
            }
        }

        public override void SetLength(long @value)
        {
            CheckDisposed();

            throw new NotSupportedException();
        }

        public override long Seek(long offset, System.IO.SeekOrigin origin)
        {
            CheckDisposed();

            throw new NotSupportedException();
        }

        public override void Flush()
        {
            CheckDisposed();

            throw new NotSupportedException();
        }

        public override void Write(byte[] buffer, int offset, int count)
        {
            CheckDisposed();

            throw new NotSupportedException();
        }

        private void CheckDisposed()
        {
            if (IsClosed)
                throw new ObjectDisposedException(GetType().FullName);
        }

        private System.IO.BinaryReader reader;
        private byte[] header;
        private int headerOffset = 0;
        private int volume = MaxVolume;
        private const int MaxVolume = 100;
    }

}
