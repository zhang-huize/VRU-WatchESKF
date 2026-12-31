package nav;
class Track {
    static native boolean step(double[] d);
    public static void main(String[] args){
        System.load(args[0]);
        for(int pass=0;pass<3;pass++){
            double[] d=new double[23];
            long[] times=new long[1200];
            for(int i=0;i<times.length;i++){
                d[0]=i*.1; double phase=i*.62;
                d[1]=3*Math.sin(phase);d[2]=.08;d[3]=.02;
                d[4]=2*Math.cos(phase);d[5]=0;d[6]=9.81+2.4*Math.sin(phase*2);
                d[17]=i*.1;d[7]=i%10==0?1:0;d[8]=.7+.13*i/6371000;d[9]=2;
                d[10]=40;d[11]=5;d[12]=1.3;d[13]=0;d[16]=9.81;
                long start=System.nanoTime();
                if(!step(d) || !Double.isFinite(d[0]+d[1]+d[3]))throw new AssertionError();
                times[i]=System.nanoTime()-start;
            }
            java.util.Arrays.sort(times);
            long total=0;for(long n:times)total+=n;
            System.out.println("mean_ms="+total/1200e6+" p99_ms="+times[1187]/1e6+" max_ms="+times[1199]/1e6);
        }
    }
}
