param([string]$Session=(Join-Path $PSScriptRoot 'docs/example'))
$ErrorActionPreference='Stop'
$dir=(Resolve-Path -LiteralPath $Session).Path
Push-Location $PSScriptRoot
try {
    if(!$env:JAVA_HOME){throw 'Set JAVA_HOME to JDK 17 first'}
    $jni="watchlogger/src/main/jni"
    $src="watchlogger/src/main/java/nav"
    $out="watchlogger/build/host"
    New-Item -ItemType Directory -Force $out | Out-Null
    & g++ -std=gnu++17 -O2 -shared -static -DHOST_TEST -DNDEBUG -DEIGEN_INITIALIZE_MATRICES_BY_ZERO "-I$jni" "-I$jni/core" "-I$jni/core/kf-gins" "-I$env:JAVA_HOME/include" "-I$env:JAVA_HOME/include/win32" "$jni/watch.cpp" "$jni/engine4.cpp" "$jni/core/kf-gins/insmech.cpp" -o "$out/eskf.dll"
    if($LASTEXITCODE){throw 'Native compilation failed'}
    & "$env:JAVA_HOME/bin/javac.exe" -encoding UTF-8 -d $out tests/Replay.java tests/LogReplay.java "$src/Pipeline.java" "$src/SessionLog.java"
    if($LASTEXITCODE){throw 'Java compilation failed'}
    & "$env:JAVA_HOME/bin/java.exe" "-Djava.library.path=$out" -cp $out nav.LogReplay $dir
    if($LASTEXITCODE){throw 'Replay failed'}
} finally {Pop-Location}
