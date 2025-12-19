/// <summary>
/// 共有メモリマネージャforC#
/// </summary>
/// 
/// 共有メモリへのアクセスを提供する．
/// しかし，C++のように一部メンバを取りだすことができない．
/// メモリから構造体をまるごと読み込んで，まるごと書きこむ事が可能．
/// 
/// 共有する構造体は，以下のようにパディングと，文字データが入る場合のコードセットを指定．
/// 配列の場合も下記を参考にされたし．
/// 値型にするため，classではなくstructを使うこと．
/// 
/// using System.Runtime.InteropServices; // ←マーシャリングに必要
/// 
/// [StructLayout(LayoutKind.Sequential, Pack = 8, CharSet = CharSet.Unicode)]
/// public unsafe struct LRF_DATA
/// {
///     // 普通の数値の場合
///     public int num_of_ray;
///
///     // 数値配列の場合
///     [MarshalAs(UnmanagedType.ByValArray, SizeConst = 1024)]
///     public float[] range;
///
///     // 文字列を送りたい場合
///	    [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 128)]
///     public string strCurrentScene;
///
///     public LRF_DATA(int x = 0)
///     {	//配列は初期化しておかないとダメなんですわ…
///         num_of_ray = x;
///         range = new float[1024];
///     }
/// };

using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.IO.MemoryMappedFiles;
using System.Runtime.InteropServices;

using RTCLib;

namespace RTCLib
{
    /// <summary>
    /// 共有メモリマネージャforC#
    /// </summary>
    /// <typeparam name="Type"></typeparam>
    public class SharedMemoryManager<Type>
        where Type : struct 
    {
        // メモリマッピング用アイテム．共有メモリっすな．
        MemoryMappedFile mmf;
        MemoryMappedViewAccessor accessor;

        // 名前付きMutex
        System.Threading.Mutex named_mutex;

        public Type local_data;

        // コンストラクタ
        public SharedMemoryManager()
        {
            //local_data = default(Type);
            local_data = new Type();

        }
        public SharedMemoryManager(string name, string named_mutex_name)
        {
            local_data = new Type();
            Open(name, named_mutex_name);
        }

        public bool Open(string name, string named_mutex_name)
        {
            int size = Marshal.SizeOf(local_data);
            mmf = MemoryMappedFile.CreateOrOpen( name, Marshal.SizeOf(local_data));
            accessor = mmf.CreateViewAccessor();
            named_mutex = new System.Threading.Mutex(false, named_mutex_name);
            return true;
        }

        public void Close()
        {
            // 共有メモリはなにもしなくても勝手に閉じるらしいよ
        }

        /// <summary>
        /// 送信データの書き込みと送信を行う
        /// </summary>
        /// <param name="send_data"></param>
        /// <returns></returns>
        public bool Write( Type send_data ) 
        {
            local_data = send_data;
            Write();
            return true;
        }

        /// <summary>
        /// 構造体を変換してメモリイメージを書きこむ．
        /// </summary>
        /// <returns></returns>
        public bool Write(  ) 
        {
            //accessor.Write<Type>(0, ref local_data);
            int size = Marshal.SizeOf(local_data);
            byte[] bytes = new byte[size];
            GCHandle gch = GCHandle.Alloc(bytes, GCHandleType.Pinned);
            Marshal.StructureToPtr(local_data, gch.AddrOfPinnedObject(), false);

            if( named_mutex != null)
                named_mutex.WaitOne();  // lock
            accessor.WriteArray(0, bytes, 0, size);
            if( named_mutex != null)
                named_mutex.ReleaseMutex(); // release

            gch.Free();

            return true;
        }

        /// <summary>
        /// 共有メモリから読み込んで構造体として取得
        /// </summary>
        public void Read()
        {
            int size = Marshal.SizeOf(local_data);
            byte[] bytes = new byte[size];
            GCHandle gch = GCHandle.Alloc(bytes, GCHandleType.Pinned);

            named_mutex?.WaitOne();  // lock
            accessor?.ReadArray<byte>(0, bytes, 0, size);

            //COMSControlStruct[] buf = new COMSControlStruct[1];
            //accessor?.ReadArray<COMSControlStruct>(0, buf, 0, 1);

            named_mutex?.ReleaseMutex(); // release

            local_data = (Type)(Marshal.PtrToStructure(gch.AddrOfPinnedObject(), typeof(Type)));

            //accessor.Read<Type>(0, out local_data);
            gch.Free();

        }


    }
}
