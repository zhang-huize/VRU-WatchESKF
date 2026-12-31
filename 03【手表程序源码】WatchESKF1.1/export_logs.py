"""Copy completed outdoor sessions from the debuggable watch app without deleting them."""
import argparse, pathlib, subprocess, re
parser=argparse.ArgumentParser()
parser.add_argument("--serial",required=True)
parser.add_argument("--out",type=pathlib.Path,default=pathlib.Path(__file__).resolve().parent/"outdoor")
args=parser.parse_args()
adb=["adb","-s",args.serial]
pkg="com.mobilewizards.watcheskf"
if b"ServiceRecord" in subprocess.check_output(adb+["shell","dumpsys","activity","services",pkg]):
    raise SystemExit("请先在手表上停止记录")
cmd=adb+["exec-out","run-as",pkg]
for name in subprocess.check_output(cmd+["ls","files/outdoor"]).decode().split():
    if not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[0-9]{3}",name):continue
    folder=args.out/name
    folder.mkdir(parents=True,exist_ok=True)
    for file in ("imu","navigation","gnss","performance"):
        dest=folder/(file+".csv")
        if dest.exists():continue
        tmp=dest.with_suffix(".part")
        source="files/outdoor/"+name+"/"+dest.name
        size=int(subprocess.check_output(cmd+["stat","-c","%s",source]))
        with tmp.open("wb") as output:
            subprocess.run(cmd+["cat",source],stdout=output,check=True)
        with tmp.open("rb") as check:
            if tmp.stat().st_size!=size or not check.readline().startswith(b"elapsed_ns,"):
                raise IOError(source)
        tmp.rename(dest)
    print(folder)
