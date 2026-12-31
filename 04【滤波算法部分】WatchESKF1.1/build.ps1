Push-Location "$PSScriptRoot/baseline"
try {
 g++ -std=gnu++17 -O2 -DNDEBUG -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -I. -Icore -Icore/kf-gins "-I$env:EIGEN3_INCLUDE_DIR" ../model/startcheck/engine4.cpp ../model/startcheck/main4.cpp core/kf-gins/insmech.cpp -static -o ../model/startcheck/WatchESKF1.1.exe
 if ($LASTEXITCODE) {throw "Build failed"}
} finally {Pop-Location}
