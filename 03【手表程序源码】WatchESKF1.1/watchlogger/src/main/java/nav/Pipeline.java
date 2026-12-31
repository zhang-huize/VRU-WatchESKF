package nav;

import java.util.Arrays;
import java.util.PriorityQueue;

// All timestamps are elapsedRealtimeNanos except UTC in the output record.
final class Pipeline {
    interface Output { void batch(double[][] rows,int count); }
    static final long START_AGE=2_000_000_000L;
    static final long DT=100_000_000L;
    static final class Event implements Comparable<Event>{
        long time,utc;
        int type;
        double[] data=new double[6];
        public int compareTo(Event e){return Long.compare(time,e.time);}
    }
    final PriorityQueue<Event> queue=new PriorityQueue<>();
    final java.util.ArrayDeque<Event> pool=new java.util.ArrayDeque<>();
    final double[][] frames=new double[10][6];
    final double[] d=new double[32];
    final Output sink;
    final long[] sensorDelay=new long[2];
    SessionLog log;
    long waiting,lastFrame,missed,slow,wallOffset;
    final double[] input=new double[32];
    int count,late,resets,index;
    long next,latest,last,offset,fixTime;
    double lat=Double.NaN,lon;
    boolean fix;
    Pipeline(Output sink){this.sink=sink;}
    static class Samples {
        final long[] times=new long[128];
        final double[][] values=new double[128][3];
        int end,n;
        long time;
        void add(Event e){
            if(e.time==time)return;
            times[end]=time=e.time;
            System.arraycopy(e.data,0,values[end],0,3);
            end=(end+1)%128;n=Math.min(n+1,128);
        }
        void mean(long after,int limit,double[] out,int base){
            Arrays.fill(out,base,base+3,0);
            int k=0;
            while(k<Math.min(n,limit)){
                int j=(end+127-k)%128;
                if(k>0 && times[j]<=after)break;
                for(int i=0;i<3;i++)out[base+i]+=values[j][i];
                k++;
            }
            for(int i=0;i<3;i++)out[base+i]/=k;
        }
    }
    Samples gyr=new Samples(),acc=new Samples();
    Event event(int type,long t){
        Event e=pool.poll();
        if(e==null)e=new Event();
        e.type=type;e.time=t;return e;
    }
    private final long[] imuLatest=new long[2];
    void push(Event e){
        // GPS delivery must not advance past a pending IMU batch.
        if(e.type<2){
            imuLatest[e.type]=Math.max(imuLatest[e.type],e.time);
            long fast=Math.max(imuLatest[0],imuLatest[1]);
            long slowest=Math.min(imuLatest[0],imuLatest[1]);
            // Bound waiting when a stream actually stops.
            latest=fast-slowest>1_000_000_000L?fast:slowest;
        }
        queue.add(e);
        while(!queue.isEmpty() && (queue.peek().time<=latest-120_000_000L || queue.size()>256)){
            Event x=queue.poll();
            if(x.time<last){
                late++;
                // Apply a recent delayed fix only to the next open epoch.
                if(x.type==2 && x.time>fixTime && last-x.time<(next==0?START_AGE:500_000_000L))consume(x);
            }
            else {consume(x);last=x.time;}
            pool.add(x);
        }
    }
    void finish(){
        while(!queue.isEmpty()){
            Event e=queue.poll();
            if(e.time>=last){consume(e);last=e.time;}
        }
        flush();
    }
    void flush(){if(count>0)sink.batch(frames,count);count=0;}
    void reset(){
        flush();next=fixTime=0;fix=false;index=0;lat=Double.NaN;
        acc=new Samples();gyr=new Samples();resets++;
    }
    void consume(Event e){
        long t=Math.max(last,e.time);
        if(next!=0 && t-next>2_000_000_000L)reset();
        while(next!=0 && next<t){
            if(next-Math.min(acc.time,gyr.time)>350_000_000L){reset();break;}
            tick();
            next+=DT;
        }
        if(next==0 && log!=null && acc.n>0 && gyr.n>0){
            if(waiting==0 || t-waiting>350000000L)waiting=t;
            if(waiting<t && waiting-Math.min(acc.time,gyr.time)<=350000000L){
                gyr.mean(waiting-DT,128,input,1);acc.mean(waiting-DT,128,input,4);
                log.sample(waiting,wallOffset+waiting/1000000,resets,-1,input);
                waiting+=DT;
            }
        }
        if(e.type==2){
            if(e.time<=fixTime)return;
            fix=true;fixTime=e.time;
            System.arraycopy(e.data,0,d,8,6);
            if(!Double.isFinite(d[13]) && d[12]>=.35 && Double.isFinite(lat)){
                double n=6371000*(d[8]-lat),east=6371000*(d[9]-lon)*Math.cos(d[8]);
                double r=Math.hypot(n,east);
                if(r>.25 && r<3.5)d[13]=Math.atan2(east,n);
            }
            lat=d[8];lon=d[9];
            if(next==0)offset=wallOffset!=0?wallOffset:e.utc-e.time/1000000;
        }else (e.type==0?acc:gyr).add(e);
        if(next==0 && fix && t-fixTime<START_AGE && acc.n*gyr.n>0 && t-Math.min(acc.time,gyr.time)<=350000000){
            waiting=0;
            next=t;
            acc.mean(0,15,d,14);
        }
    }
    void tick(){
        long start=System.nanoTime();
        d[0]=index++*.1;
        gyr.mean(next-DT,128,d,1);acc.mean(next-DT,128,d,4);
        d[7]=fix?1:0;fix=false;
        if(log!=null)System.arraycopy(d,0,input,0,index==1?32:17);
        d[17]=fixTime*1e-9;
        if(!Track.step(d))throw new IllegalStateException("滤波异常");
        double[] row=frames[count++];
        row[0]=offset+next/1000000;
        System.arraycopy(d,0,row,1,4);
        row[5]=(next-fixTime)/1e6;
        long duration=System.nanoTime()-start;
        total+=duration;peak=Math.max(peak,duration);ticks++;
        if(duration>DT)slow++;
        if(lastFrame!=0)missed+=Math.max(0,(next-lastFrame)/DT-1);
        lastFrame=next;
        if(log!=null){
            log.sample(next,(long)row[0],resets,index-1,input);
            log.solution(next,(long)row[0],resets,index-1,d,duration,fixTime);
        }
        if(count==10)flush();
    }
    long total,peak,ticks;
}



