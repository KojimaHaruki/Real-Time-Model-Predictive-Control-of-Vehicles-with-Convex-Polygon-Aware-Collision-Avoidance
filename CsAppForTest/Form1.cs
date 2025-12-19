using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using RTCLib;
using System.ComponentModel;
using System.Data;
using System.Drawing;
using System.Windows.Forms;
using System.Windows.Forms.DataVisualization.Charting;
using SubLib;

namespace RTCLib
{
    public partial class Form1 : Form
    {
        private Timer timer1;
        private IContainer components;
        private Chart chart1;

        public Form1()
        {
            //ScottPlot.Plottable.ScatterPlotList pointList = new ScottPlot.Plottable.ScatterPlotList();
            SharedMemoryManager<COMSObservationStruct> shm2mat = new SharedMemoryManager<COMSObservationStruct>();
            SharedMemoryManager<COMSControlStruct> shm2coms = new SharedMemoryManager<COMSControlStruct>();

            shm2mat.Open("COMS_OBSERVATION", "COMS_OBSERVATION_MUTEX");
            shm2coms.Open("COMS_CONTROL_INPUT", "COMS_CONTROL_INPUT_MUTEX");
            InitializeComponent();
            shm2coms.Read();
            var control_input = shm2coms.local_data;

            // FormにChartコントロール(chart1)を
            // 貼り付け済みであることを前提にしています。

            // サンプル用のデータです。 
            //double[] pointX = { 1.0, 2.0, 3.0, 4.0, 5.0 };
            //double[] pointY = { 1.0, 2.0, 3.0, 4.0, 5.0 };

            //
            // 貼り付けたChartコントロールには
            // 初期値のデータがセットされているので、一旦クリアします
            //
            chart1.ChartAreas.Clear();
            chart1.Series.Clear();
            //timer1.Interval = 1000;
            //timer1.Enabled = true;

            // 「chartArea」という名前のエリアを生成します
            ChartArea chartArea = new ChartArea("chartArea");

            // 生成したエリアをChartコントロールに追加します。
            chart1.ChartAreas.Add(chartArea);

            // Series(系列)を生成します
            Series series = new Series();

            // 系列の種類を折れ線グラフ(Line)に設定します
            series.ChartType = SeriesChartType.Point;

            // 系列の凡例を設置します
            series.LegendText = "凡例1";

            // 系列のポイント情報をセットします
            for (int i = 0; i < 25; i++)
            {
                series.Points.AddXY(control_input.p_trajy[i], control_input.p_trajx[i]);
                series.Points.AddXY(control_input.y_goal, control_input.x_goal);
            }
            // 生成・設定した系列をChartコントロールに追加します
            chart1.Series.Add(series);
            showChart(chart1);
        }
        private void showChart(Chart chart)
        {

            //-----------------------
            // チャートに値をセット
            //-----------------------
            chart.Series[0].Points.Clear();
           
        }
        private void InitializeComponent()
        {
            this.components = new System.ComponentModel.Container();
            System.Windows.Forms.DataVisualization.Charting.ChartArea chartArea1 = new System.Windows.Forms.DataVisualization.Charting.ChartArea();
            System.Windows.Forms.DataVisualization.Charting.Legend legend1 = new System.Windows.Forms.DataVisualization.Charting.Legend();
            System.Windows.Forms.DataVisualization.Charting.Series series1 = new System.Windows.Forms.DataVisualization.Charting.Series();
            this.chart1 = new System.Windows.Forms.DataVisualization.Charting.Chart();
            this.timer1 = new System.Windows.Forms.Timer(this.components);
            ((System.ComponentModel.ISupportInitialize)(this.chart1)).BeginInit();
            this.SuspendLayout();
            // 
            // chart1
            // 
            chartArea1.Name = "ChartArea1";
            this.chart1.ChartAreas.Add(chartArea1);
            legend1.Name = "Legend1";
            this.chart1.Legends.Add(legend1);
            this.chart1.Location = new System.Drawing.Point(319, 61);
            this.chart1.Name = "chart1";
            series1.ChartArea = "ChartArea1";
            series1.Legend = "Legend1";
            series1.Name = "Series1";
            this.chart1.Series.Add(series1);
            this.chart1.Size = new System.Drawing.Size(623, 442);
            this.chart1.TabIndex = 0;
            this.chart1.Text = "chart1";
            // 
            // Form1
            // 
            this.ClientSize = new System.Drawing.Size(1009, 527);
            this.Controls.Add(this.chart1);
            this.Name = "Form1";
            this.Load += new System.EventHandler(this.Form1_Load);
            ((System.ComponentModel.ISupportInitialize)(this.chart1)).EndInit();
            this.ResumeLayout(false);

        }

        private void Form1_Load(object sender, EventArgs e)
        {
        }

        private void chart1_Click(object sender, EventArgs e)
        {
           
        }
    }
}

//namespace FormScottPlot41_RealTime
//{

//    // 以下のコントロールがFormに追加されていることを前提にしています
//    // ScottPlotのコントロール(FormsPlot1)
//    // タイマーのコントロール (timer1)

//    public partial class Form1 : Form
//    {
//        // 動的にポイントを追加できるScatterPointListを作成します。
//        ScottPlot.Plottable.ScatterPlotList pointList = new ScottPlot.Plottable.ScatterPlotList();

//        // 波形の生成に使うカウンタです
//        int counter = 0;
//        double point = 0.0;

//        public Form1()
//        {
//            InitializeComponent();

//            // ScottPlotのコントロールに、ScatterPointListを追加します。
//            formsPlot1.Plot.Add(pointList);

//            // タイマーの処理を開始します
//            timer1.Start();
//        }

//        //
//        // タイマーの処理です
//        // インターバルは100msに設定しています
//        //
//        private void timer1_Tick(object sender, EventArgs e)
//        {

//            // 3周期ごとにY軸を初期化して、のこぎり型の波形を生成します。
//            if (counter % 3 == 0) { point = 0.0; }

//            // pointListにデータを追加します。
//            // 既にコントロールにも追加しているので、ここで追加したデータも
//            // Render()の際に合わせて表示されます
//            pointList.Add(counter, point);

//            // ポイントデータに合わせて表示範囲を自動調整します。
//            formsPlot1.Plot.AxisAuto();

//            // コントロールを描画します
//            // pointList
//            formsPlot1.Render();

//            // カウンタの更新です。
//            point++;
//            counter++;

//            // 一定数でグラフを初期化します。
//            if (counter > 100)
//            {
//                pointList.Clear();
//                counter = 0;
//                point = 0;
//            }
//        }
//    }
//}
//namespace Program
//{
//    public partial class Form1 : Form
//    {
//        private Chart chart1;

//        public Form1()
//        {
//            InitializeComponent();

//            // FormにChartコントロール(chart1)を
//            // 貼り付け済みであることを前提にしています。

//            // サンプル用のデータです。 
//            double[] pointX = { 1.0, 2.0, 3.0, 4.0, 5.0 };
//            double[] pointY = { 1.0, 1.5, 1.1, 2.0, 1.8 };

//            //
//            // 貼り付けたChartコントロールには
//            // 初期値のデータがセットされているので、一旦クリアします
//            //
//            chart1.ChartAreas.Clear();
//            chart1.Series.Clear();

//            // 「chartArea」という名前のエリアを生成します
//            ChartArea chartAria = new ChartArea("chartArea");

//            // 生成したエリアをChartコントロールに追加します。
//            chart1.ChartAreas.Add(chartAria);

//            // Series(系列)を生成します
//            Series series = new Series();

//            // 系列の種類を折れ線グラフ(Line)に設定します
//            series.ChartType = SeriesChartType.Point;

//            // 系列の凡例を設置します
//            series.LegendText = "凡例1";

//            // 系列のポイント情報をセットします
//            for (int i = 0; i < 5; i++)
//            {
//                series.Points.AddXY(pointX[i], pointY[i]);
//            }
//            // 生成・設定した系列をChartコントロールに追加します
//            chart1.Series.Add(series);
//        }



//        private void InitializeComponent()
//        {
//            System.Windows.Forms.DataVisualization.Charting.ChartArea chartArea1 = new System.Windows.Forms.DataVisualization.Charting.ChartArea();
//            System.Windows.Forms.DataVisualization.Charting.Legend legend1 = new System.Windows.Forms.DataVisualization.Charting.Legend();
//            System.Windows.Forms.DataVisualization.Charting.Series series1 = new System.Windows.Forms.DataVisualization.Charting.Series();
//            this.chart1 = new System.Windows.Forms.DataVisualization.Charting.Chart();
//            ((System.ComponentModel.ISupportInitialize)(this.chart1)).BeginInit();
//            this.SuspendLayout();
//            // 
//            // chart1
//            // 
//            chartArea1.Name = "ChartArea1";
//            this.chart1.ChartAreas.Add(chartArea1);
//            legend1.Name = "Legend1";
//            this.chart1.Legends.Add(legend1);
//            this.chart1.Location = new System.Drawing.Point(131, 63);
//            this.chart1.Name = "chart1";
//            series1.ChartArea = "ChartArea1";
//            series1.Legend = "Legend1";
//            series1.Name = "Series1";
//            this.chart1.Series.Add(series1);
//            this.chart1.Size = new System.Drawing.Size(542, 396);
//            this.chart1.TabIndex = 0;
//            this.chart1.Text = "chart1";
//            this.chart1.Click += new System.EventHandler(this.chart1_Click);
//            // 
//            // Form1
//            // 
//            this.ClientSize = new System.Drawing.Size(957, 526);
//            this.Controls.Add(this.chart1);
//            this.Name = "Form1";
//            ((System.ComponentModel.ISupportInitialize)(this.chart1)).EndInit();
//            this.ResumeLayout(false);

//        }

//        private void chart1_Click(object sender, EventArgs e)
//        {

//        }
//    }
//}