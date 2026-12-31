package nav;

import android.content.Context;
import android.content.SharedPreferences;
import java.util.Locale;

// Separate records per wrist. Only validated estimates survive a session.
final class Profile {
    private final SharedPreferences prefs;
    final boolean right;
    private final String key;
    Profile(Context context){
        prefs=context.getSharedPreferences("personal_v1",Context.MODE_PRIVATE);
        right=prefs.getBoolean("right",false);
        key=right?"right_data":"left_data";
    }
    String wrist(){return right?"右手":"左手";}
    void switchSide(){prefs.edit().putBoolean("right",!right).apply();}
    void clear(){prefs.edit().remove(key).apply();}
    void load(double[] d){
        String[] data=prefs.getString(key,"").split(",");
        if(data.length!=9)return;
        double[] tmp=new double[9];
        try{
            for(int i=0;i<9;i++){
                tmp[i]=Double.parseDouble(data[i]);
                if(!Double.isFinite(tmp[i]))return;
            }
        }catch(NumberFormatException ex){return;}
        System.arraycopy(tmp,0,d,23,9);
    }
    boolean save(double[] d){
        if(d[24]==0 && d[29]==0)return true;
        StringBuilder s=new StringBuilder();
        for(int i=23;i<32;i++){
            if(!Double.isFinite(d[i]))return false;
            if(i>23)s.append(',');
            s.append(d[i]);
        }
        String data=s.toString();
        return data.equals(prefs.getString(key,"")) || prefs.edit().putString(key,data).commit();
    }
    String summary(){
        double[] d=new double[32];load(d);
        return wrist()+" · "+(d[24]>=2?String.format(Locale.US,"步长 %.2f m",d[23]):"步长学习中")
            +"\n摆臂轴 "+(int)d[29]+" 窗 · β "+(d[31]>=3?Math.round(d[30])+"°":"学习中");
    }
}
