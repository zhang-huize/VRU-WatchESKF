package nav;

import android.app.*;
import android.content.*;
import android.hardware.*;
import android.location.*;
import android.os.*;
import android.util.Log;
import java.util.Locale;

public final class Track extends Service implements SensorEventListener, LocationListener {
    static {System.loadLibrary("eskf");}
    static native boolean step(double[] d);
    static volatile String status="等待启动";
    static volatile boolean running;
    private final HandlerThread worker=new HandlerThread("Navigation");
    private final Pipeline pipe=new Pipeline(this::report);
    private Profile profile;
    private SensorManager sensors;
    private LocationManager gps;
    private PowerManager.WakeLock wake;
    private BatteryManager battery;
    private int initialCharge;
    private long started,cpuStart;
    private volatile boolean closing;
    static volatile long keepUntil;
    private long accAt,gyrAt,delay;
    private final FixClock clock=new FixClock();
    private int fixes,visible=-1,used;
    private boolean watching;
    private final GnssStatus.Callback satellites=new GnssStatus.Callback(){
        @Override public void onSatelliteStatusChanged(GnssStatus s){
            visible=s.getSatelliteCount();used=0;
            for(int i=0;i<visible;i++)if(s.usedInFix(i))used++;
        }
        @Override public void onStopped(){visible=-1;used=0;}
    };
    private void stopWatching(){
        if(watching){gps.unregisterGnssStatusCallback(satellites);watching=false;}
    }
    private void diagnose(Handler h){
        if(closing)return;
        long now=SystemClock.elapsedRealtime();
        boolean a=accAt>0 && now-accAt<1000,g=gyrAt>0 && now-gyrAt<1000;
        if(pipe.next==0 || !a || !g){
            String location=fixes==0?"GPS 尚无定位":"GPS "+fixes+" 次  原始时差 "+delay+" ms";
            status=location+"\n卫星 "+(visible<0?"--":used+"/"+visible)+"  "+((now-started)/1000)+" s"+
                "\n加速度 "+(a?"正常":"等待")+"  陀螺 "+(g?"正常":"等待");
        }
        if(now>=keepUntil)stopWatching();
        h.postDelayed(()->diagnose(h),1000);
    }

    public IBinder onBind(Intent i){return null;}
    public int onStartCommand(Intent i,int flags,int id){return START_NOT_STICKY;}
    public void onCreate(){
        super.onCreate();
        keepUntil=SystemClock.elapsedRealtime()+180000;running=true;status="正在启动传感器";
        NotificationManager nm=getSystemService(NotificationManager.class);
        nm.createNotificationChannel(new NotificationChannel("nav","导航",NotificationManager.IMPORTANCE_LOW));
        PendingIntent open=PendingIntent.getActivity(this,0,new Intent(this,Main.class),PendingIntent.FLAG_IMMUTABLE);
        startForeground(1,new Notification.Builder(this,"nav").setSmallIcon(android.R.drawable.ic_menu_mylocation)
            .setContentTitle("WatchESKF 运行中").setContentIntent(open).setOngoing(true).build());
        sensors=getSystemService(SensorManager.class);
        gps=getSystemService(LocationManager.class);
        battery=getSystemService(BatteryManager.class);
        initialCharge=charge();started=SystemClock.elapsedRealtime();
        worker.start();
        Handler h=new Handler(worker.getLooper());
        h.post(()->{
            cpuStart=Debug.threadCpuTimeNanos();
            long before=SystemClock.elapsedRealtimeNanos();
            long wall=System.currentTimeMillis();
            pipe.wallOffset=wall-(before+SystemClock.elapsedRealtimeNanos())/2000000L;
            try{
                profile=new Profile(this);
                profile.load(pipe.d);
                pipe.log=new SessionLog(new java.io.File(getFilesDir(),"outdoor"));
                Log.i("WatchESKF","session="+pipe.log.dir.getName());
                recordStats();
            }catch(Exception ex){fail(ex);}
        });
        try {
            if(!gps.isProviderEnabled(LocationManager.GPS_PROVIDER))throw new IllegalStateException("请开启定位");
            wake=getSystemService(PowerManager.class).newWakeLock(PowerManager.PARTIAL_WAKE_LOCK,"WatchESKF:nav");
            wake.acquire();
            for(int type:new int[]{Sensor.TYPE_ACCELEROMETER,Sensor.TYPE_GYROSCOPE}){
                Sensor s=sensors.getDefaultSensor(type);
                if(s==null || !sensors.registerListener(this,s,20000,80000,h))
                    throw new IllegalStateException("缺少加速度计或陀螺仪");
            }
            watching=gps.registerGnssStatusCallback(satellites,h);
            h.post(()->diagnose(h));
            gps.requestLocationUpdates(LocationManager.GPS_PROVIDER,1000,0,this,worker.getLooper());
        }catch(RuntimeException ex){fail(ex);}
    }
    private void fail(Exception ex){
        status="停止 "+ex.getMessage();closing=true;stopSelf();
    }
    private void send(Pipeline.Event e){
        try{
            pipe.push(e);
            if(SystemClock.elapsedRealtime()>=nextStats)recordStats();

        }catch(RuntimeException ex){fail(ex);}
    }
    public void onSensorChanged(SensorEvent s){
        if(closing)return;
        if(s.sensor.getType()==Sensor.TYPE_ACCELEROMETER)accAt=SystemClock.elapsedRealtime();
        else gyrAt=SystemClock.elapsedRealtime();
        int type=s.sensor.getType()==Sensor.TYPE_ACCELEROMETER?0:1;
        long arrival=SystemClock.elapsedRealtimeNanos();
        pipe.sensorDelay[type]=arrival-s.timestamp;
        Pipeline.Event e=pipe.event(type,Math.min(s.timestamp,arrival));
        for(int j=0;j<3;j++){
            if(!Float.isFinite(s.values[j]))return;
            e.data[j]=s.values[j];
        }
        send(e);
    }
    public void onAccuracyChanged(Sensor s,int i){}
    public void onLocationChanged(Location l){
        if(closing || !Double.isFinite(l.getLatitude()+l.getLongitude()))return;
        long received=SystemClock.elapsedRealtimeNanos();
        long raw=l.getElapsedRealtimeNanos();
        long aligned=clock.align(raw,l.getTime(),received);
        try{
            fixes++;
            delay=(received-raw)/1000000;
            pipe.log.location(raw,l.getTime(),received,aligned,pipe.wallOffset+received/1000000,
                l.getLatitude(),l.getLongitude(),l.hasAltitude()?l.getAltitude():Double.NaN,
                l.hasSpeed()?l.getSpeed():Double.NaN,l.hasBearing()?l.getBearing():Double.NaN,
                l.hasAccuracy()?l.getAccuracy():Double.NaN,l.hasVerticalAccuracy()?l.getVerticalAccuracyMeters():Double.NaN,
                l.hasSpeedAccuracy()?l.getSpeedAccuracyMetersPerSecond():Double.NaN,
                l.hasBearingAccuracy()?l.getBearingAccuracyDegrees():Double.NaN);
        }catch(RuntimeException ex){fail(ex);return;}
        if(aligned==0)return;
        Pipeline.Event e=pipe.event(2,aligned);
        e.utc=pipe.wallOffset+aligned/1000000;
        double[] v=e.data;
        v[0]=Math.toRadians(l.getLatitude());v[1]=Math.toRadians(l.getLongitude());
        v[2]=l.hasAltitude() && Double.isFinite(l.getAltitude())?l.getAltitude():0;
        v[3]=l.hasAccuracy() && Float.isFinite(l.getAccuracy())?Math.max(2,l.getAccuracy()):20;
        v[4]=l.hasSpeed() && l.getSpeed()>=0 && l.getSpeed()<=5?l.getSpeed():-1;
        v[5]=l.hasBearing() && (!l.hasBearingAccuracy() || l.getBearingAccuracyDegrees()<90)?
            Math.toRadians(l.getBearing()):Double.NaN;
        send(e);
    }
    private long nextStats;
    private void recordStats(){
        long ms=SystemClock.elapsedRealtime();
        if(pipe.next==0)Log.i("WatchESKF","waiting fixes="+fixes+" delay_ms="+delay+
            " used="+used+" visible="+visible+" acc_age="+(ms-accAt)+" gyro_age="+(ms-gyrAt));
        pipe.log.performance(SystemClock.elapsedRealtimeNanos(),System.currentTimeMillis(),ms-started,
            charge(),battery.getIntProperty(BatteryManager.BATTERY_PROPERTY_CURRENT_NOW),
            battery.getIntProperty(BatteryManager.BATTERY_PROPERTY_CAPACITY),battery.isCharging(),
            Debug.threadCpuTimeNanos()-cpuStart,pipe);
        nextStats=ms+10000;
    }
    private int charge(){return battery.getIntProperty(BatteryManager.BATTERY_PROPERTY_CHARGE_COUNTER);}
    // Synchronous handoff. A future asynchronous uploader must copy rows before returning.
    private void upload(double[][] rows,int count){}
    private void report(double[][] rows,int count){
        keepUntil=0;stopWatching();
        upload(rows,count);
        double[] r=rows[count-1];
        int now=charge();
        String power=now<=0 || initialCharge<=0 || battery.isCharging() || now>initialCharge?"--":
            String.format(Locale.US,"%.2f mAh",(initialCharge-now)*.001);
        String info=String.format(Locale.US,"%.6f  %.6f\n%.2f m/s   %s\nGPS %.1fs · %d 帧\n均值 %.3f 峰值 %.2f ms\n整机 %s",
            r[1],r[2],r[4],Double.isFinite(r[3])?Math.round(r[3])%360+"°":"--",r[5]/1000,count,
            pipe.total/1e6/pipe.ticks,pipe.peak/1e6,power);
        if(!closing)status=info;
        if(pipe.ticks%100==0 || closing)metrics(power);
    }
    private void metrics(String power){
        double sec=(SystemClock.elapsedRealtime()-started)*.001;
        Log.i("WatchESKF",String.format(Locale.US,
            "seconds=%.1f frames=%d avg_ms=%.4f max_ms=%.3f worker_cpu_s=%.3f late=%d resets=%d initial_uAh=%d current_uAh=%d battery=%s",
            sec,pipe.ticks,pipe.total/1e6/pipe.ticks,pipe.peak/1e6,(Debug.threadCpuTimeNanos()-cpuStart)/1e9,
            pipe.late,pipe.resets,initialCharge,charge(),power));
    }
    public void onDestroy(){
        boolean failed=closing;closing=true;
        sensors.unregisterListener(this);gps.removeUpdates(this);
        new Handler(worker.getLooper()).post(()->{
            stopWatching();
            boolean saved=false;
            try(SessionLog log=pipe.log){
                if(log!=null && !failed){
                    pipe.finish();
                    recordStats();
                    saved=true;
                }
            }catch(Exception ex){saved=false;status="日志错误 "+ex.getMessage();}
            finally{
                if(wake!=null && wake.isHeld())wake.release();
                if(saved){
                    status="已保存 "+pipe.log.dir.getName();
                    if(pipe.ticks>0 && !profile.save(pipe.d))status="日志已保存，标定写入失败";
                }
                running=false;
            }
        });
        worker.quitSafely();

        super.onDestroy();
    }
}



