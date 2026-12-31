package nav;
import java.io.*;
import java.nio.file.*;
import static java.lang.Math.*;

public class LogReplay {
    public static void main(String[] args)throws Exception{
        for(String path:args)verify(Paths.get(path));
    }
    static void verify(Path path)throws Exception{
        try(BufferedReader imu=Files.newBufferedReader(path.resolve("imu.csv"));
            BufferedReader nav=Files.newBufferedReader(path.resolve("navigation.csv"))){
            boolean personal=imu.readLine().contains("prior_length");nav.readLine();
            String line;double[] d=new double[personal?32:23];
            int count=0,different=0;
            double maxMeters=0,maxSpeed=0;
            while((line=imu.readLine())!=null){
                String[] x=line.split(",",-1);
                int i=Integer.parseInt(x[3]);if(i<0)continue;
                String[] y=nav.readLine().split(",",-1);
                if(x.length!=(personal?22:13) || (y.length!=18 && y.length!=23))throw new IOException("column count");
                for(int j=0;j<4;j++)if(!x[j].equals(y[j]))throw new IOException("frame alignment");
                if(personal && i==0)for(int k=0;k<9;k++)d[23+k]=Double.parseDouble(x[13+k]);
                d[0]=i*.1;
                for(int j=0;j<3;j++){
                    d[1+j]=Double.parseDouble(x[7+j]);d[4+j]=Double.parseDouble(x[4+j]);
                    if(i==0)d[14+j]=Double.parseDouble(x[10+j]);
                }
                d[7]=y[11].isEmpty()?0:1;
                if(d[7]==1)d[17]=Long.parseLong(y[11])*1e-9;
                if(d[7]==1)for(int j=0;j<6;j++)d[8+j]=Double.parseDouble(y[12+j]);
                if(!Track.step(d))throw new AssertionError();
                for(int j=0;j<5;j++)if(Double.compare(d[j],Double.parseDouble(y[4+j]))!=0){different++;break;}
                maxMeters=max(maxMeters,111195*hypot(d[0]-Double.parseDouble(y[4]),
                    (d[1]-Double.parseDouble(y[5]))*cos(toRadians(d[0]))));
                maxSpeed=max(maxSpeed,abs(d[3]-Double.parseDouble(y[7])));
                if(y.length==23 && Boolean.getBoolean("strict")){
                    for(int k=18;k<=22;k++){
                        if(k==20){
                            if(!y[k].equals(new String[]{"none","raw","fallback","distance","history"}[(int)d[k]]))throw new AssertionError();
                        }else if(Double.compare(d[k],Double.parseDouble(y[k]))!=0)throw new AssertionError();
                    }
                }
                count++;
            }
            if(nav.readLine()!=null)throw new IOException("extra solutions");
            System.out.println("frames="+count+" different="+different+" maxMeters="+maxMeters+" maxSpeed="+maxSpeed);
            if(Boolean.getBoolean("strict") && (different!=0 || count==0))throw new AssertionError();
        }
    }
}

