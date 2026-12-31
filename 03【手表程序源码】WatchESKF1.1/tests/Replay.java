package nav;
import java.nio.file.*;
import java.util.*;
import static java.lang.Math.*;

class Track {
    static {System.loadLibrary("eskf");}
    static native boolean step(double[] data);
}
public class Replay {
    static double value(String s,double def){
        return s.isEmpty() || s.equalsIgnoreCase("nan")?def:Double.parseDouble(s);
    }

    static void delayedFix(){
        List<double[]> rows=new ArrayList<>();
        Pipeline p=new Pipeline((batch,n)->{
            for(int i=0;i<n;i++)rows.add(batch[i].clone());
        });
        long base=10000000000L;
        for(int i=0;i<100;i++){
            long time=base+20000000L*i;
            for(int s=0;s<2;s++){
                Pipeline.Event e=p.event(s,time);
                e.data[2]=s==0?9.81:0;p.push(e);
            }
            if(i==20){
                Pipeline.Event fix=p.event(2,base);
                fix.utc=100000;fix.data=new double[]{.7,2.,10,5,-1,Double.NaN};p.push(fix);
            }
        }
        p.flush();
        if(p.late!=1 || rows.size()<10 || !Double.isNaN(rows.get(0)[3]) ||
           rows.get(0)[0]!=100000+rows.get(0)[5])throw new AssertionError();
        p.push(p.event(0,base+5000000000L));p.push(p.event(0,base+5500000000L));
        if(p.resets!=1)throw new AssertionError();
    }
    public static void main(String[] args)throws Exception{
        delayedFix();
        double dist=0,dv=0;int matches=0;
        double[] profile=new double[9];
        for(String name:args){
            Path dir=Paths.get(name);
            ArrayList<double[]> rows=new ArrayList<>();
            Pipeline p=new Pipeline((batch,n)->{
                if(n<1||n>10)throw new AssertionError();
                for(int i=0;i<n;i++)rows.add(batch[i].clone());
            });
            ArrayList<Pipeline.Event> events=new ArrayList<>();
            for(String file:new String[]{"watch_imu.csv","watch_fix.csv"}){
                List<String> input=Files.readAllLines(dir.resolve(file));
                for(String line:input.subList(1,input.size())){
                    String[] x=line.split(",",-1);
                    if(file.contains("imu")){
                        if(!x[0].startsWith("ACC")&&!x[0].startsWith("GYR"))continue;
                        Pipeline.Event e=p.event(x[0].startsWith("ACC")?0:1,Long.parseLong(x[2]));
                        for(int k=0;k<3;k++)e.data[k]=value(x[k+3],0)-(x[0].contains("UNCAL")?value(x[k+6],0):0);
                        events.add(e);
                    }else if(x[1].equalsIgnoreCase("gps")){
                        Pipeline.Event e=p.event(2,Long.parseLong(x[11]));
                        e.utc=Long.parseLong(x[8]);
                        double speed=value(x[5],-1);
                        e.data=new double[]{toRadians(value(x[2],0)),toRadians(value(x[3],0)),value(x[4],0),
                            max(2,value(x[6],20)),speed>=0 && speed<=5?speed:-1,
                            value(x[10],45)<90?toRadians(value(x[7],Double.NaN)):Double.NaN};
                        events.add(e);
                    }
                }
            }
            if(Boolean.getBoolean("inherit"))System.arraycopy(profile,0,p.d,23,9);
            p.log=new SessionLog(new java.io.File("watchlogger/build/replay"));
            Collections.sort(events);
            long[] next=new long[2];
            for(Pipeline.Event e:events){
                if(e.type<2 && Boolean.getBoolean("thin")){
                    if(e.time<next[e.type])continue;
                    next[e.type]=max(next[e.type]+20000000,e.time+10000000);
                }
                p.push(e);
            }
            p.finish();p.log.close();
            LogReplay.verify(p.log.dir.toPath());
            System.arraycopy(p.d,23,profile,0,9);
            System.out.println("profile="+Arrays.toString(profile));
            if(rows.isEmpty())throw new AssertionError();
            int headings=0;
            double prev=0;
            for(double[] r:rows){
                if(prev!=0 && r[0]-prev!=100 || !Double.isFinite(r[1]+r[2]+r[4]) || r[4]<0)throw new AssertionError();
                if(Double.isFinite(r[3]))headings++;
                prev=r[0];
            }
            Map<Long,String[]> phone=new HashMap<>();
            for(String line:Files.readAllLines(dir.resolve("phone_fix.csv"))){
                String[] x=line.split(",",-1);
                if(x[1].equals("GPS"))phone.putIfAbsent((long)rint(Double.parseDouble(x[8])/1000),x);
            }
            Path base=dir.getParent().getParent().getParent().getParent();
            for(String line:Files.readAllLines(base.resolve("model/track3/matched.csv"))){
                String[] x=line.split(",",-1);
                if(!x[0].equals(dir.getParent().getFileName().toString()))continue;
                double utc=Double.parseDouble(x[2]);
                String[] pos=phone.get((long)rint(utc));
                int idx=(int)round((utc*1000-rows.get(0)[0])/100);
                if(idx<0 || idx>=rows.size() || pos==null)continue;
                double[] r=rows.get(idx);
                if(abs(r[0]-utc*1000)>55)continue;
                dist+=pow(111195*hypot(r[1]-Double.parseDouble(pos[2]),(r[2]-Double.parseDouble(pos[3]))*cos(toRadians(r[1]))),2);
                dv+=pow(r[4]-Double.parseDouble(x[28]),2);
                matches++;
            }
            System.out.printf("%s frames=%d headings=%d mean=%.4f ms max=%.4f ms resets=%d%n",
                dir.getParent().getFileName(),rows.size(),headings,p.total/1e6/p.ticks,p.peak/1e6,p.resets);
        }
        System.out.printf("matches=%d position=%.3f m speed=%.4f m/s%n",matches,sqrt(dist/matches),sqrt(dv/matches));
    }
}




