param([string]$Python='python',[string]$Compiler='gcc')
$ErrorActionPreference='Stop'
$projectRoot=Split-Path $PSScriptRoot -Parent
Push-Location (Join-Path $projectRoot 'Firmware')
try {
  New-Item -ItemType Directory -Force 'tests/output' | Out-Null
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -include tests/spin_dispatch_stubs.h -ICore/Inc -Itests/stubs tests/test_spin_dispatch.c Core/Src/chassis_motion.c -lm -o tests/output/test_spin_dispatch.exe
  if($LASTEXITCODE -ne 0){throw 'Chassis spin dispatch compilation failed'}
  & './tests/output/test_spin_dispatch.exe'
  if($LASTEXITCODE -ne 0){throw 'Chassis spin dispatch tests failed'}
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -Itests/stubs -ICore/Inc tests/test_arm_forearm.c Core/Src/arm_action1.c -o tests/output/test_arm_forearm.exe
  if($LASTEXITCODE -ne 0){throw 'Forearm actual-driver compilation failed'}
  & './tests/output/test_arm_forearm.exe'
  if($LASTEXITCODE -ne 0){throw 'Forearm actual-driver tests failed'}
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -ICore/Inc -Itests/stubs tests/test_imu_adapter.c Core/Src/imu.c -lm -o tests/output/test_imu_adapter.exe
  if($LASTEXITCODE -ne 0){throw 'IMU adapter compilation failed'}
  & './tests/output/test_imu_adapter.exe'
  if($LASTEXITCODE -ne 0){throw 'IMU adapter tests failed'}
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -Itests/servo_mocks -ICore/Inc tests/servo_pwm_smoke.c Core/Src/servo_pwm.c -o tests/output/servo_pwm_smoke.exe
  if($LASTEXITCODE -ne 0){throw 'Servo physical-channel regression compilation failed'}
  & './tests/output/servo_pwm_smoke.exe'
  if($LASTEXITCODE -ne 0){throw 'Servo physical-channel regression failed'}
  & $Python -B -X utf8 'tests/test_vision.py'
  if($LASTEXITCODE -ne 0){throw 'Camera host tests failed'}
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -IApp -ICore/Inc tests/test_body_spin.c App/body_spin.c -lm -o tests/output/test_body_spin.exe
  if($LASTEXITCODE -ne 0){throw 'Body spin compilation failed'}
  & './tests/output/test_body_spin.exe'
  if($LASTEXITCODE -ne 0){throw 'Body spin tests failed'}
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -IApp tests/test_vision_protocol.c App/vision_protocol.c -o tests/output/test_vision_protocol.exe
  if($LASTEXITCODE -ne 0){throw 'ASCII parser compilation failed'}
  & './tests/output/test_vision_protocol.exe'
  if($LASTEXITCODE -ne 0){throw 'ASCII parser tests failed'}
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -DTASK1_TAUGHT_PATH_ENABLED=1 -Itests/stubs -IApp -ICore/Inc tests/test_fire_task.c App/fire_task.c App/body_spin.c App/task1_board.c App/vision_align.c App/vision_protocol.c App/task1_taught_path.c -lm -o tests/output/test_fire_task.exe
  if($LASTEXITCODE -ne 0){throw 'Host controller compilation failed'}
  & './tests/output/test_fire_task.exe'
  if($LASTEXITCODE -ne 0){throw 'Controller host tests failed'}
} finally {Pop-Location}
