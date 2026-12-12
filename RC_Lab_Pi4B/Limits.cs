// Child supervisor. No controller code can run until Windows confirms all limits.
// Build x64 with the .NET Framework compiler included in 64-bit Windows 10/11.
using System;
using System.Diagnostics;
using System.ComponentModel;
using System.Runtime.InteropServices;
using System.Globalization;
using System.IO;

class Limits {
    const uint AFFINITY=0x10, JOB_MEMORY=0x200, KILL_ON_CLOSE=0x2000;
    const uint ENABLE=1, HARD_CAP=4;
    const int Extended=9, Cpu=15;

    [StructLayout(LayoutKind.Sequential)]
    struct ExtendedInfo {
        public long ProcessTime, JobTime;
        public uint Flags;
        public UIntPtr MinWS, MaxWS;
        public uint MaxProcess;
        public UIntPtr Affinity;
        public uint Priority, Scheduling;
        public ulong ReadOps, WriteOps, OtherOps, ReadBytes, WriteBytes, OtherBytes;
        public UIntPtr ProcessLimit, JobLimit, PeakProcess, PeakJob;
    }
    [StructLayout(LayoutKind.Sequential)]
    struct CpuInfo { public uint Flags, Rate; }

    [DllImport("kernel32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    static extern IntPtr CreateJobObject(IntPtr attr,string name);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool SetInformationJobObject(IntPtr job,int type,ref ExtendedInfo info,int size);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool SetInformationJobObject(IntPtr job,int type,ref CpuInfo info,int size);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool QueryInformationJobObject(IntPtr job,int type,out ExtendedInfo info,int size,IntPtr len);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool QueryInformationJobObject(IntPtr job,int type,out CpuInfo info,int size,IntPtr len);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool AssignProcessToJobObject(IntPtr job,IntPtr process);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool IsProcessInJob(IntPtr process,IntPtr job,out bool result);
    [DllImport("kernel32.dll", SetLastError=true)]
    static extern bool CloseHandle(IntPtr handle);
    [DllImport("kernel32.dll")]
    static extern uint GetActiveProcessorCount(ushort group);

    static void Check(bool ok,string step) {
        if(!ok)throw new Win32Exception(Marshal.GetLastWin32Error(),step+" failed ("+Marshal.GetLastWin32Error()+")");
    }

    static int Main(string[] args) {
        IntPtr job=IntPtr.Zero;
        Process child=null;
        try {
            if(!Environment.Is64BitProcess || args.Length!=2)throw new Exception("Start with node launch.cjs");
            uint count=GetActiveProcessorCount(0xffff);
            if(count==0 || count>64)throw new Exception("This profile needs one Windows processor group.");
            long available=Process.GetCurrentProcess().ProcessorAffinity.ToInt64();
            ulong mask=0;
            int cores=0;
            for(int i=0;i<64&&cores<4;i++){
                if(((ulong)available & (1UL<<i))!=0){mask|=1UL<<i;cores++;}
            }
            if(cores<1)throw new Exception("No logical processors available.");
            // Conservative i9 development budget. 10% of one logical processor per slot.
            uint rate=(uint)(1000*cores)/count;
            const ulong budget=2147483648UL;
            job=CreateJobObject(IntPtr.Zero,null);
            Check(job!=IntPtr.Zero,"CreateJobObject");
            ExtendedInfo ext=new ExtendedInfo();
            ext.Flags=AFFINITY|JOB_MEMORY|KILL_ON_CLOSE;
            ext.Affinity=new UIntPtr(mask);ext.JobLimit=new UIntPtr(budget);
            int es=Marshal.SizeOf(typeof(ExtendedInfo)),cs=Marshal.SizeOf(typeof(CpuInfo));
            Check(SetInformationJobObject(job,Extended,ref ext,es),"Set memory and affinity");
            CpuInfo cpu=new CpuInfo{Flags=ENABLE|HARD_CAP,Rate=rate};
            Check(SetInformationJobObject(job,Cpu,ref cpu,cs),"Set CPU hard cap");
            ProcessStartInfo psi=new ProcessStartInfo(args[0],"--max-old-space-size=1536 --v8-pool-size=2 \""+args[1]+"\"");
            psi.UseShellExecute=false;psi.RedirectStandardInput=true;
            psi.CreateNoWindow=true;
            child=Process.Start(psi);
            Check(AssignProcessToJobObject(job,child.Handle),"Assign controller");
            bool member;
            Check(IsProcessInJob(child.Handle,job,out member),"Check controller membership");
            Check(QueryInformationJobObject(job,Extended,out ext,es,IntPtr.Zero),"Check job limits");
            Check(QueryInformationJobObject(job,Cpu,out cpu,cs,IntPtr.Zero),"Check CPU hard cap");
            if(!member || ext.JobLimit.ToUInt64()!=budget || (ext.Flags&(AFFINITY|JOB_MEMORY|KILL_ON_CLOSE))!=(AFFINITY|JOB_MEMORY|KILL_ON_CLOSE) ||
               ext.Affinity.ToUInt64()!=mask || cpu.Flags!=(ENABLE|HARD_CAP) || cpu.Rate!=rate ||
               (ulong)child.ProcessorAffinity.ToInt64()!=mask)throw new Exception("Windows limit verification failed.");
            Console.WriteLine("LIMITS "+cores+" "+count+" "+rate+" "+budget+" "+child.Id);
            Console.Out.Flush();
            child.StandardInput.WriteLine("RUN");child.StandardInput.Flush();
            // Forward the bounded binary measurement stream. Child stdout goes to the host.
            var pump=new System.Threading.Thread(delegate(){
                try {
                    Stream src=Console.OpenStandardInput(), dst=child.StandardInput.BaseStream;
                    byte[] buffer=new byte[65536];
                    int len;
                    while((len=src.Read(buffer,0,buffer.Length))>0){
                        dst.Write(buffer,0,len);dst.Flush();
                    }
                }
                catch(IOException){}
                finally {try{child.StandardInput.Close();}catch{}}
            });
            pump.IsBackground=true;pump.Start();
            child.WaitForExit();
            if(QueryInformationJobObject(job,Extended,out ext,es,IntPtr.Zero))
                Console.Error.WriteLine("Controller peak committed bytes: "+ext.PeakJob.ToUInt64());
            return child.ExitCode;
        }catch(Exception e){
            Console.Error.WriteLine("Controller disabled: "+e.Message);
            if(child!=null){try{if(!child.HasExited)child.Kill();}catch{}}
            return 1;
        }finally{
            if(job!=IntPtr.Zero)CloseHandle(job);
        }
    }
}

