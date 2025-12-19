using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Runtime.InteropServices;
using RTCLib;


namespace SubLib
{
    [StructLayout(LayoutKind.Sequential, Pack = 1, CharSet = CharSet.Unicode)]
    public struct COMSControlStruct
    {
        public int N;
        public int count;
        public double tireAngle;
        public double velocity;
        public double x_goal;
        public double y_goal;
        [MarshalAs(UnmanagedType.ByValArray, SizeConst = 25)]
        public double[] p_trajx;
        [MarshalAs(UnmanagedType.ByValArray, SizeConst = 25)]
        public double[] p_trajy;
    }

    public class MatlabToCOMS
    {
        SharedMemoryManager<COMSControlStruct> shm =
            new SharedMemoryManager<COMSControlStruct>();

        public bool Open(string name, string named_mutex_name)
        {
            return shm.Open(name, named_mutex_name);
        }

        public COMSControlStruct Get()
        {
            return shm.local_data;
        }

        public void Set(COMSControlStruct tmp)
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
}