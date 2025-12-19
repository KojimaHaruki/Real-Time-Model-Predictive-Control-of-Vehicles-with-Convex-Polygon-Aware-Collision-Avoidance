using System;
using System.Runtime.InteropServices;

namespace RTCLib
{
	// 本当は別ファイルにしたほうがいいんですけど，
	// アセンブリ参照の設定が面倒なので同じファイルに書いてしまいます．

	// 共有データ定義
	// Example of packet data definition file
    // 
    // Data packet must be "struct", with sequential memory layout.
    // Unicode character set or ASCII character set is recommended.
    //
    // Since the memory layout must have fixed size, 
    // Marshal the array member variables as ByValArray as examples

    [StructLayout(LayoutKind.Sequential, Pack = 1, CharSet = CharSet.Unicode)]
    public struct COMSObservationStruct
    {
		public int count;
		public double globalX;
		public double globalY;
		public double globalYaw;
		public double velocity;
		public double tireAngle;
        public int step;
        public double delta;
       
      
    }

    //[StructLayout(LayoutKind.Sequential, Pack = 1, CharSet = CharSet.Unicode)]
    //public struct COMSControlStruct
    //{
    //    public int N;
    //    public int count;
    //    public double tireAngle;
    //    public double velocity;
    //    public double x_goal;
    //    public double y_goal;
    //    [MarshalAs(UnmanagedType.ByValArray, SizeConst = 25)]
    //    public double[] p_trajx;
    //    [MarshalAs(UnmanagedType.ByValArray, SizeConst = 25)]
    //    public double[] p_trajy;
    //}

    //Matlab からコールする場合のラッパー．
    // MatlabでGenericsのクラス生成が面倒なのでラッパー．
    public class COMSToMatlab{
     	SharedMemoryManager<COMSObservationStruct> shm = 
     		new SharedMemoryManager<COMSObservationStruct>();
     	
     	public bool Open(string name, string named_mutex_name)
     	{
     		return shm.Open(name, named_mutex_name);
     	}
     	
     	public COMSObservationStruct Get()
     	{
     		return shm.local_data;
     	}
     	
     	public void Set(COMSObservationStruct tmp)
     	{
     		shm.local_data = tmp;
     	}
     	
     	public void Write()
     	{
     		shm.Write();
     	}
     	
     	public void Read()
     	{
     		shm.Read();
     	}
    }

    //    public class MatlabToCOMS
    //    {
    //        SharedMemoryManager<COMSControlStruct> shm =
    //            new SharedMemoryManager<COMSControlStruct>();

    //        public bool Open(string name, string named_mutex_name)
    //        {
    //            return shm.Open(name, named_mutex_name);
    //        }

    //        public COMSControlStruct Get()
    //        {
    //            return shm.local_data;
    //        }

    //        public void Set(COMSControlStruct tmp)
    //        {
    //            shm.local_data = tmp;
    //        }

    //        public void Write()
    //        {
    //            shm.Write();
    //        }

    //        public void Read()
    //        {
    //            shm.Read();
    //        }
    //    }

}
