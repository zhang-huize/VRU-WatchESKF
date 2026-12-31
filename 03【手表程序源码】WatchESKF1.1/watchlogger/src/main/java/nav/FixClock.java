package nav;

// Translate a provider with future-dated fixes into the boot-time domain.
// Only past callbacks are used. The earliest arrival bounds the unknown latency.
final class FixClock {
    private long lastRaw,lastUtc,lastAligned;
    private long advance;
    long align(long raw,long utc,long received){
        if(raw<=0 || received<=0 || raw<=lastRaw)return 0;
        long lead=raw-received;
        if(lead>2_000_000_000L)return 0;
        // A provider restart or change of clock mapping invalidates old calibration.
        if(lastRaw!=0 && (raw-lastRaw>10_000_000_000L ||
                Math.abs((utc-lastUtc)*1_000_000L-(raw-lastRaw))>150_000_000L))
            advance=0;
        if(lead>advance)advance=lead;
        long aligned=raw-advance;
        if(aligned<=lastAligned)return 0;
        lastRaw=raw;lastUtc=utc;lastAligned=aligned;
        return aligned;
    }
}
