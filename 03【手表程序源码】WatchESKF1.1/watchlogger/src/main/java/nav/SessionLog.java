package nav;

import java.io.*;
import java.text.SimpleDateFormat;
import java.util.*;

final class SessionLog implements Closeable {
    private final List<BufferedWriter> files=new ArrayList<>();
    private final BufferedWriter imu,nav,gps,perf;
    final File dir;
    private final StringBuilder line=new StringBuilder(384);

    SessionLog(File root) throws IOException {
        String stamp=new SimpleDateFormat("yyyyMMdd_HHmmss_SSS",Locale.US).format(new Date());
        dir=new File(root,stamp);
        if(!dir.mkdirs())throw new IOException("无法创建日志目录");
        try {
            imu=open("imu","elapsed_ns,utc_ms,segment,frame,ax_mps2,ay_mps2,az_mps2,gx_radps,gy_radps,gz_radps,init_ax,init_ay,init_az,prior_length,prior_steps,prior_hz,axis_x,axis_y,axis_z,axis_windows,beta_deg,beta_windows");
            nav=open("navigation","elapsed_ns,utc_ms,segment,frame,lat_deg,lon_deg,heading_deg,speed_mps,state,compute_ms,fix_age_ms,fix_elapsed_ns,used_lat_rad,used_lon_rad,used_alt_m,used_accuracy_m,used_speed_mps,used_bearing_rad,step_length_m,step_windows,speed_source,personal_weight,speed_obs_mps");
            gps=open("gnss","elapsed_ns,utc_ms,received_ns,lat_deg,lon_deg,alt_m,speed_mps,bearing_deg,accuracy_m,vertical_accuracy_m,speed_accuracy_mps,bearing_accuracy_deg,aligned_ns,received_session_utc_ms");
            perf=open("performance","elapsed_ns,utc_ms,runtime_ms,charge_uAh,current_uA,battery_pct,charging,worker_cpu_ms,frames,avg_ms,max_ms,late_events,resets,missed_epochs,over_100ms,acc_arrival_ms,gyro_arrival_ms");
            flush();
        }catch(IOException ex){close();throw ex;}
    }
    private BufferedWriter open(String name,String header)throws IOException{
        BufferedWriter w=new BufferedWriter(new OutputStreamWriter(
            new FileOutputStream(new File(dir,name+".csv")),"UTF-8"),32768);
        files.add(w);w.write(header);w.newLine();return w;
    }
    private StringBuilder begin(long ns,long utc){
        line.setLength(0);return line.append(ns).append(',').append(utc);
    }
    private void finish(BufferedWriter w){
        try{w.write(line.append('\n').toString());}
        catch(IOException ex){throw new UncheckedIOException(ex);}
    }
    void sample(long ns,long utc,int segment,int index,double[] d){
        begin(ns,utc).append(',').append(segment).append(',').append(index);
        for(int j=4;j<=6;j++)line.append(',').append(d[j]);
        for(int j=1;j<=3;j++)line.append(',').append(d[j]);
        if(index==0)for(int j=14;j<=16;j++)line.append(',').append(d[j]);
        else line.append(",,,");
        if(index==0)for(int j=23;j<32;j++)line.append(',').append(d[j]);
        else line.append(",,,,,,,,,");
        finish(imu);
    }
    private static final String[] SOURCES={"none","raw","fallback","distance","history"};
    void solution(long ns,long utc,int segment,int index,double[] d,long cost,long fix){
        begin(ns,utc).append(',').append(segment).append(',').append(index);
        for(int j=0;j<4;j++)line.append(',').append(d[j]);
        line.append(',').append((int)d[4]).append(',').append(cost/1e6).append(',').append((ns-fix)/1e6);
        if(d[7]!=0){
            line.append(',').append(fix);
            for(int j=8;j<=13;j++)line.append(',').append(d[j]);
        }else line.append(",,,,,,,");
        line.append(',').append(d[18]).append(',').append((int)d[19]).append(',')
            .append(SOURCES[(int)d[20]]).append(',').append(d[21]).append(',').append(d[22]);
        finish(nav);
    }
    void location(long ns,long utc,long received,long aligned,long sessionUtc,double... data){
        begin(ns,utc).append(',').append(received);
        for(double v:data)line.append(',').append(v);
        line.append(',').append(aligned).append(',').append(sessionUtc);
        finish(gps);
    }
    void performance(long ns,long utc,long runtime,int charge,int current,int pct,boolean charging,long cpu,Pipeline p){
        begin(ns,utc).append(',').append(runtime).append(',').append(charge).append(',').append(current)
            .append(',').append(pct).append(',').append(charging).append(',').append(cpu/1e6)
            .append(',').append(p.ticks).append(',').append(p.total/1e6/Math.max(1,p.ticks))
            .append(',').append(p.peak/1e6).append(',').append(p.late).append(',').append(p.resets)
            .append(',').append(p.missed).append(',').append(p.slow)
            .append(',').append(p.sensorDelay[0]/1e6).append(',').append(p.sensorDelay[1]/1e6);
        finish(perf);
        try{flush();}catch(IOException ex){throw new UncheckedIOException(ex);}
    }
    private void flush()throws IOException{for(BufferedWriter w:files)w.flush();}
    public void close()throws IOException{
        IOException error=null;
        for(BufferedWriter w:files)try{w.close();}catch(IOException ex){error=ex;}
        if(error!=null)throw error;
    }
}
