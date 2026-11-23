# 실행 스크립트들이 source 한다. 세션 기록 폴더를 ENDOWRIST_SESSION_DIR 로 잡는다.
#
# 파이프라인 콘솔(Gr00t-H/bin/pipeline)이 세션을 열면 그 폴더 경로를 /dev/shm/endowrist_session_dir 에 적어 둔다.
# 그 뒤에 띄운 제어기는 기록을 그 폴더에 같이 남긴다:
#   coord_<팔>_<시각>.csv, ..._servo.csv   상위 제어기 (upper_teleop.py)
#   fr3_<팔>_<시각>.log                    FR3 제어기 콘솔 출력
# 세션이 없으면 (파일 없음 / 폴더 없음) 예전처럼 upper_control_v2/logs/ 에 남는다.
# 직접 정하려면 띄우기 전에:  export ENDOWRIST_SESSION_DIR=/path/to/folder
if [ -z "${ENDOWRIST_SESSION_DIR:-}" ] && [ -r /dev/shm/endowrist_session_dir ]; then
    _d="$(cat /dev/shm/endowrist_session_dir)"
    if [ -d "$_d" ]; then
        export ENDOWRIST_SESSION_DIR="$_d"
        echo "[세션] 기록 폴더: $ENDOWRIST_SESSION_DIR"
    fi
    unset _d
fi

# FR3 제어기 스크립트용: 콘솔 출력을 세션 폴더에도 남긴다 (화면에도 그대로 나온다).
log_console_to_session() {   # $1 = 파일 이름 앞부분 (예: fr3_right)
    if [ -n "${ENDOWRIST_SESSION_DIR:-}" ] && [ -d "$ENDOWRIST_SESSION_DIR" ]; then
        exec > >(tee -i -a "$ENDOWRIST_SESSION_DIR/$1_$(date +%Y%m%d_%H%M%S).log") 2>&1
    fi
}
