package nav;
import java.nio.file.*;
import java.util.*;
import static java.lang.Math.*;

// Hold the original IMU grid and initialization fixed. Change only GNSS scheduling.
public class SyncTest {
    static List<String[]> read(Path path)throws Exception{
        List<String[]> rows=new ArrayList<>();
        List<String> lines=Files.readAllLines(path);
        for(String line:lines.subList(1,lines.size()))rows.add(line.split(",",-1));
        return rows;
    }
    static double v(String[] r,int i){return Double.parseDouble(r[i]);}
    static long t(String[] r,int i){return Long.parseLong(r[i]);}
    static double[][] run(List<String[]> imu,List<String[]> nav,Map<Long,Long> times){
        double[][] out=new double[imu.size()][5];
        Queue<String[]> fixes=new ArrayDeque<>();
        for(String[] n:nav)if(!n[11].isEmpty())fixes.add(n);
        double[] d=new double[23];
        int moved=0;
        for(int i=0;i<imu.size();i++){
            String[] x=imu.get(i);
            d[0]=i*.1;
            for(int k=0;k<3;k++){
                d[1+k]=v(x,7+k);d[4+k]=v(x,4+k);
                if(i==0)d[14+k]=v(x,10+k);
            }
            d[7]=0;
            if(!fixes.isEmpty() && times.get(t(fixes.peek(),11))<=t(x,0)){
                String[] y=fixes.remove();d[7]=1;
                d[17]=times.get(t(y,11))*1e-9;
                if(t(x,0)!=t(y,0))moved++;
                for(int k=0;k<6;k++)d[8+k]=v(y,12+k);
            }
            if(!Track.step(d))throw new AssertionError();
            System.arraycopy(d,0,out[i],0,5);
        }
        if(!fixes.isEmpty())throw new AssertionError();
        System.out.println("moved="+moved);
        return out;
    }
    public static void main(String[] args)throws Exception{
        FixClock c=new FixClock();
        long b=10000000000L;
        if(c.align(b,1000,b+200000000)!=b || c.align(b,1000,b+300000000)!=0)throw new AssertionError();
        Pipeline pipe=new Pipeline((rows,count)->{});
        pipe.wallOffset=1234;
        for(int k=0;k<2;k++)pipe.push(pipe.event(k,b));
        Pipeline.Event fix=pipe.event(2,b+700000000);
        fix.data=new double[]{.7,2.,10,5,-1,Double.NaN};
        fix.utc=999999;pipe.push(fix);
        for(int k=0;k<2;k++)for(int j=1;j<60;j++){
            Pipeline.Event e=pipe.event(k,b+j*20000000L);
            e.data[2]=k==0?9.81:0;pipe.push(e);
            if(j==49 && k==0)break;
        }
        if(pipe.late!=0 || pipe.offset!=1234 || pipe.resets!=0)throw new AssertionError();
        Path p=Paths.get(args[0]);
        List<String[]> imu=read(p.resolve("imu.csv")),nav=read(p.resolve("navigation.csv"));
        imu.removeIf(x->t(x,3)<0);
        Map<Long,Long> raw=new HashMap<>(),aligned=new HashMap<>();
        c=new FixClock();
        long last=0;
        for(String[] x:read(p.resolve("gnss.csv"))){
            long r=t(x,0),z=c.align(r,t(x,1),t(x,2));
            if(z<=last || z>t(x,2))throw new AssertionError();
            last=z;raw.put(r,r);aligned.put(r,z);
        }
        double[][] a=run(imu,nav,raw),d=run(imu,nav,aligned);
        double[] total=new double[3],peak=new double[3];
        int[] count=new int[3];int state=0,missing=0;
        for(int i=0;i<a.length;i++){
            double[] x=a[i],y=d[i];
            double[] err={111195*hypot(x[0]-y[0],(x[1]-y[1])*cos(toRadians(x[0]))),abs(x[3]-y[3]),abs(IEEEremainder(x[2]-y[2],360))};
            if(x[4]!=y[4])state++;
            if(Double.isFinite(x[2])!=Double.isFinite(y[2]))missing++;
            for(int k=0;k<3;k++)if(Double.isFinite(err[k])){
                count[k]++;total[k]+=err[k]*err[k];peak[k]=max(peak[k],err[k]);
            }
        }
        for(int k=0;k<3;k++)System.out.println(count[k]+" rms="+sqrt(total[k]/count[k])+" max="+peak[k]);
        System.out.println("state="+state+" heading availability="+missing);
    }
}

