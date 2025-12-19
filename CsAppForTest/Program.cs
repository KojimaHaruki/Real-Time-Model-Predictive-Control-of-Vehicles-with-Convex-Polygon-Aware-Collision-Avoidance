using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Drawing;
using System.Data;
using System.Windows.Forms.DataVisualization.Charting;
using System.Windows.Forms;
using RTCLib;
using SubLib;


namespace CsAppForTest
{
    class Program
        
    {
        [STAThread]
       
        static void Main(string[] args)
        {
            SharedMemoryManager<COMSObservationStruct> shm2mat = new SharedMemoryManager<COMSObservationStruct>();
            SharedMemoryManager<COMSControlStruct> shm2coms = new SharedMemoryManager<COMSControlStruct>();

            shm2mat.Open("COMS_OBSERVATION", "COMS_OBSERVATION_MUTEX");
            shm2coms.Open("COMS_CONTROL_INPUT", "COMS_CONTROL_INPUT_MUTEX");
            //shm2mat.Open("COMS_OBSERVATION", "TEST_MUTEX");
            //shm2coms.Open("COMS_CONTROL", "TEST2_MUTEX");
            

            COMSObservationStruct current_state = new COMSObservationStruct();
            current_state.count = 0;
            current_state.globalX = 0;
            current_state.globalY = 0;
            current_state.globalYaw = 0;
            current_state.tireAngle = 0;
            current_state.velocity = 0;
            current_state.delta = 0.20;
            int vehicle_model = 2;
            double K_V = 0.6;
            double T_V = 0.2;
            double K_delta = 0.6;
            double T_delta = 0.2;


            //shm2coms.Read();
            //var control_input = shm2coms.local_data;
            //control_input.p_trajx = new double[3];
            //control_input.p_trajy = new double[25, 1, 25];
            //Application.EnableVisualStyles();
            //Application.SetCompatibleTextRenderingDefault(false);
            //Application.Run(new Form1());


            //Task.Run(SubTask1);
            //Task.Run(SubTask2);



            if (vehicle_model == 1)

            {
                for (int i = 0; i < 1000; i++)
                {
                    shm2coms.Read();
                    var control_input = shm2coms.local_data;
                    ////control_input.p_trajx = new double[3];
                    //Random rnd = new Random();    // Randomオブジェクトの作成
                    ///*rnd.Next(-10, 10)*/;  //1以上10未満の値がランダムに出力
                    //double x =rnd.Next(-100,100);


                    // send to matlab test
                    current_state.count = i;
                    current_state.globalX = current_state.globalX + current_state.velocity * Math.Cos(current_state.globalYaw) * current_state.delta;
                    current_state.globalY = current_state.globalY + current_state.velocity * Math.Sin(current_state.globalYaw) * current_state.delta;
                    current_state.globalYaw = current_state.globalYaw + current_state.velocity * Math.Sin(current_state.tireAngle) / (1.53) * current_state.delta;
                    current_state.tireAngle = current_state.tireAngle + ( control_input.tireAngle * K_delta - current_state.tireAngle) * current_state.delta / T_delta;
                    current_state.tireAngle = current_state.tireAngle <= 0.68 ? current_state.tireAngle : 0.68;
                    current_state.tireAngle = current_state.tireAngle <= -0.68 ? -0.68 : current_state.tireAngle;
                    current_state.velocity = current_state.velocity + (control_input.velocity *K_V - current_state.velocity)*current_state.delta/T_V/*+ x*0.0005*/;
                    current_state.velocity = current_state.velocity <= 1.38 ? current_state.velocity : 1.38;
                    //current_state.step = (double)current_state.count;

                    shm2mat.local_data = current_state;
                    shm2mat.Write(current_state);

                    //Application.EnableVisualStyles();
                    //Application.SetCompatibleTextRenderingDefault(false);
                    //Application.Run(new Form1());

                    // tmp.count = i;
                    // tmp.globalX = 100 + i * 0.01;
                    // tmp.globalY = 200 + i * 0.01;
                    // tmp.globalYaw = 300 + i * 0.01;
                    // tmp.tireAngle = 10 + i * 0.01;
                    //  shm2mat.local_data = tmp;
                    // shm2mat.Write(tmp);


                    //shm2coms.Read();
                    //var tmp2 = shm2coms.local_data;







                    Console.Write(" cnt:" + control_input.count.ToString());
                    Console.Write(" tire ang:" + control_input.tireAngle.ToString());
                    Console.Write(" N:" + control_input.N.ToString());
                    Console.Write(" Vel:" + control_input.velocity.ToString());
                    Console.Write(" sokudo:" + current_state.velocity.ToString());
                    Console.Write("タイヤ角" + current_state.tireAngle.ToString());
                    Console.Write(" ステップ:" + current_state.step.ToString());
                    //Console.Write(" 目標ｘ:" + control_input.x_goal.ToString());
                    //Console.Write(" 目標ｙ:" + control_input.y_goal.ToString());
                    //Console.Write(" 予測ｘ:" + control_input.p_trajx[24].ToString());
                    //Console.Write(" 予測y:" + control_input.p_trajy[24].ToString());
                    Console.WriteLine();
                    //Application.EnableVisualStyles();
                    //Application.SetCompatibleTextRenderingDefault(false);
                    //Application.Run(new Form1());
                    //DispThreadInfo("[アプリケーション");

                    // 並行処理
                    //var t = Task.Run(() => DispThreadInfo("[タスク"));
                    //t.Wait();
                    //Task.Run(SubTask1);
                    //Task.Run(SubTask2);

                    System.Threading.Thread.Sleep(200);
                }
            }
            else if (vehicle_model == 2)
            {

                for (int i = 0; i < 1000; i++)
                {
                    shm2coms.Read();
                    var control_input = shm2coms.local_data;
                    ////control_input.p_trajx = new double[3];
                    //Random rnd = new Random();    // Randomオブジェクトの作成
                    ///*rnd.Next(-10, 10)*/;  //1以上10未満の値がランダムに出力
                    //double x =rnd.Next(-100,100);


                    // send to matlab test
                    current_state.count = i;
                    current_state.globalX = current_state.globalX + current_state.velocity * Math.Cos(current_state.globalYaw) * current_state.delta;
                    current_state.globalY = current_state.globalY + current_state.velocity * Math.Sin(current_state.globalYaw) * current_state.delta;
                    current_state.globalYaw = current_state.globalYaw + current_state.velocity * Math.Sin(current_state.tireAngle) / (1.53) * current_state.delta;
                    current_state.tireAngle = current_state.tireAngle + control_input.tireAngle * current_state.delta;
                    current_state.tireAngle = current_state.tireAngle <= 0.69 ? current_state.tireAngle : 0.69;
                    current_state.tireAngle = current_state.tireAngle <= -0.69 ? -0.69 : current_state.tireAngle;
                    current_state.velocity = current_state.velocity + control_input.velocity * current_state.delta /*+ x*0.0005*/;
                    current_state.velocity = current_state.velocity <= 1.0 ? current_state.velocity : 1.0; /*1.11*/
                    //current_state.step = (double)current_state.count;

                    shm2mat.local_data = current_state;
                    shm2mat.Write(current_state);

                    //Application.EnableVisualStyles();
                    //Application.SetCompatibleTextRenderingDefault(false);
                    //Application.Run(new Form1());

                    // tmp.count = i;
                    // tmp.globalX = 100 + i * 0.01;
                    // tmp.globalY = 200 + i * 0.01;
                    // tmp.globalYaw = 300 + i * 0.01;
                    // tmp.tireAngle = 10 + i * 0.01;
                    //  shm2mat.local_data = tmp;
                    // shm2mat.Write(tmp);


                    //shm2coms.Read();
                    //var tmp2 = shm2coms.local_data;







                    Console.Write(" cnt:" + control_input.count.ToString());
                    Console.Write(" tire ang:" + control_input.tireAngle.ToString());
                    Console.Write(" N:" + control_input.N.ToString());
                    Console.Write(" Vel:" + control_input.velocity.ToString());
                    Console.Write(" sokudo:" + current_state.velocity.ToString());
                    Console.Write("タイヤ角" + current_state.tireAngle.ToString());
                    Console.Write(" ステップ:" + current_state.step.ToString());
                    //Console.Write(" 目標ｘ:" + control_input.x_goal.ToString());
                    //Console.Write(" 目標ｙ:" + control_input.y_goal.ToString());
                    //Console.Write(" 予測ｘ:" + control_input.p_trajx[24].ToString());
                    //Console.Write(" 予測y:" + control_input.p_trajy[24].ToString());
                    Console.WriteLine();
                    //Application.EnableVisualStyles();
                    //Application.SetCompatibleTextRenderingDefault(false);
                    //Application.Run(new Form1());
                    //DispThreadInfo("[アプリケーション");

                    // 並行処理
                    //var t = Task.Run(() => DispThreadInfo("[タスク"));
                    //t.Wait();
                    //Task.Run(SubTask1);
                    //Task.Run(SubTask2);

                    System.Threading.Thread.Sleep(200);
                }
            }

           
        }
    }
        //static void SubTask1()
        //{
        //    for (int j = 0; j < 1000; j++) {
        //        Application.Run(new Form1());
        //        System.Threading.Thread.Sleep(1000);
        //    }
        //}
        //static async void SubTask2()
        //{
        //    for (int k = 0; k < 1000; k++)
        //    {
                
        //        Application.Exit();
        //       await Task.Delay(10000);

        //    }
        //}








    }
        //static void SubTask2()
        //{
        //    Thread.Sleep(5000);
          
        //    Application.Exit();
        //}
        //static void DispThreadInfo(String str)
        //{
        //    // 現在のマネージドスレッドの識別子を表示
        //    //Console.WriteLine("{0}スレッドID] => {1}", str, Thread.CurrentThread.ManagedThreadId);
        //    Application.Run(new Form1());
        //}
    

