package nav;

import android.app.Activity;
import android.content.Intent;
import android.os.Bundle;
import android.view.Gravity;
import android.widget.*;
import static android.Manifest.permission.*;

public final class Main extends Activity {
    TextView state;
    Button toggle,personal;
    private void showProfile(){
        if(Track.running)return;
        Profile p=new Profile(this);
        new android.app.AlertDialog.Builder(this)
            .setTitle(p.summary())
            .setItems(new String[]{p.right?"切换到左手":"切换到右手","清除当前手标定","返回"},(dialog,which)->{
                if(Track.running)return;
                if(which==0){p.switchSide();refreshProfile();}
                if(which==1)new android.app.AlertDialog.Builder(this)
                    .setMessage("清除"+p.wrist()+"的步长和摆臂参数？保留测试日志。")
                    .setNegativeButton("取消",null)
                    .setPositiveButton("清除",(d,i)->{if(!Track.running){p.clear();refreshProfile();}}).show();
            }).show();
    }
    private void refreshProfile(){personal.setText(new Profile(this).wrist()+" · 个人标定");}
    boolean keepDuringRun;
    final Runnable update=new Runnable(){
        public void run(){
            if(!Track.running)keepDuringRun=false;
            state.setKeepScreenOn(Track.running && (keepDuringRun ||
                android.os.SystemClock.elapsedRealtime()<Track.keepUntil));
            state.setText(Track.running ? Track.status : Track.status+"\n"+(checkSelfPermission(ACCESS_BACKGROUND_LOCATION)==0?"后台定位已允许":"点此设置后台定位"));
            personal.setVisibility(Track.running?android.view.View.GONE:android.view.View.VISIBLE);
            toggle.setText(Track.running?"停止":"开始");
            state.postDelayed(this,1000);
        }
    };
    public void onCreate(Bundle b){
        super.onCreate(b);
        LinearLayout root=new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);root.setGravity(Gravity.CENTER);
        state=new TextView(this);state.setGravity(Gravity.CENTER);state.setTextSize(12);
        state.setOnClickListener(v->{
            if(!Track.running){
                try{
                    startActivity(new Intent(android.provider.Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
                        android.net.Uri.parse("package:"+getPackageName())));
                }catch(android.content.ActivityNotFoundException ex){
                    Toast.makeText(this,"请在系统应用权限中设置定位",Toast.LENGTH_LONG).show();
                }
                return;
            }
            keepDuringRun=!keepDuringRun;
            Toast.makeText(this,keepDuringRun?"测试期间保持亮屏":"仅首次搜星限时亮屏",Toast.LENGTH_SHORT).show();
            state.removeCallbacks(update);update.run();
        });
        toggle=new Button(this);
        toggle.setOnClickListener(v->{
            Intent i=new Intent(this,Track.class);
            if(Track.running)stopService(i);
            else if(checkSelfPermission(ACCESS_FINE_LOCATION)!=0)
                requestPermissions(new String[]{ACCESS_COARSE_LOCATION,ACCESS_FINE_LOCATION},1);
            else startForegroundService(i);
        });
        personal=new Button(this);
        personal.setTextSize(12);refreshProfile();
        personal.setOnClickListener(v->showProfile());
        root.addView(state);root.addView(toggle);root.addView(personal);setContentView(root);
    }
    public void onRequestPermissionsResult(int code,String[] names,int[] results){
        super.onRequestPermissionsResult(code,names,results);
        if(checkSelfPermission(ACCESS_FINE_LOCATION)==0)toggle.performClick();
        else Track.status="请允许精确定位";
    }
    public void onResume(){super.onResume();update.run();}
    public void onPause(){state.removeCallbacks(update);super.onPause();}
}

