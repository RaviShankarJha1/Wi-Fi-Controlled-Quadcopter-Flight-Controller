import time

import streamlit as st



from arduino.app_utils import Bridge





# ============================================================

# PAGE CONFIG

# ============================================================



st.set_page_config(

    page_title="UNO Q Quad-X Flight Controller",

    page_icon="🚁",

    layout="wide",

    initial_sidebar_state="collapsed",

)





# ============================================================

# SESSION STATE

# ============================================================



if "flight_page" not in st.session_state:

    st.session_state["flight_page"] = False



if "status" not in st.session_state:

    st.session_state["status"] = "Waiting for STM32..."



if "bridge_ok" not in st.session_state:

    st.session_state["bridge_ok"] = False



if "pid_tuner_status" not in st.session_state:

    st.session_state["pid_tuner_status"] = None





# RC values



if "roll" not in st.session_state:

    st.session_state["roll"] = 1500



if "pitch" not in st.session_state:

    st.session_state["pitch"] = 1500



if "throttle" not in st.session_state:

    st.session_state["throttle"] = 1000



if "yaw" not in st.session_state:

    st.session_state["yaw"] = 1500





# ============================================================

# CSS

# ============================================================



st.markdown(

    """

    <style>



    .main-title {

        font-size: 38px;

        font-weight: 800;

        margin-bottom: 25px;

    }



    .step-title {

        font-size: 30px;

        font-weight: 800;

        margin-top: 10px;

        margin-bottom: 20px;

    }



    .locked-box {

        padding: 18px;

        border-radius: 10px;

        background-color: #f4dada;

        color: #b00000;

        font-weight: 700;

        margin-top: 18px;

    }



    .success-box {

        padding: 18px;

        border-radius: 10px;

        background-color: #d9f0dc;

        color: #176b2c;

        font-weight: 700;

        margin-top: 18px;

    }



    .warning-box {

        padding: 18px;

        border-radius: 10px;

        background-color: #f5efc8;

        color: #8a6400;

        font-weight: 700;

        margin-bottom: 15px;

    }



    .motor-box {

        border: 1px solid #aaa;

        border-radius: 10px;

        padding: 15px;

        text-align: center;

        font-weight: 700;

    }



    </style>

    """,

    unsafe_allow_html=True,

)





# ============================================================

# HEADER

# ============================================================



st.markdown(

    """

    <div class="main-title">

        🚁 UNO Q Quad-X Flight Controller

    </div>

    """,

    unsafe_allow_html=True,

)





# ============================================================

# HELPERS

# ============================================================



def bridge_bool(value):

    """

    Convert the different forms that Bridge may return

    into a Python boolean.

    """



    if isinstance(value, bool):

        return value



    if value is None:

        return False



    if isinstance(value, int):

        return value != 0



    if isinstance(value, float):

        return value != 0.0



    text = str(value).strip().lower()



    return text in (

        "1",

        "true",

        "yes",

        "on",

    )





def get_calibration_status():

    try:

        value = Bridge.call(

            "get_calibration_status"

        )



        st.session_state["bridge_ok"] = True



        return bridge_bool(value)



    except Exception as e:



        st.session_state["bridge_ok"] = False



        st.session_state["status"] = (

            f"Bridge error: {e}"

        )



        return False





def get_armed_status():

    try:

        value = Bridge.call(

            "get_armed_status"

        )



        st.session_state["bridge_ok"] = True



        return bridge_bool(value)



    except Exception as e:



        st.session_state["bridge_ok"] = False



        st.session_state["status"] = (

            f"Bridge error: {e}"

        )



        return False





def send_control():

    try:

        Bridge.call(

            "set_control",

            int(st.session_state["roll"]),

            int(st.session_state["pitch"]),

            int(st.session_state["throttle"]),

            int(st.session_state["yaw"]),

        )



        st.session_state["bridge_ok"] = True



    except Exception as e:



        st.session_state["bridge_ok"] = False



        st.session_state["status"] = (

            f"Bridge error: {e}"

        )





def arm():

    try:

        Bridge.call(

            "arm_controller"

        )



        st.session_state["status"] = (

            "ARM command sent"

        )



    except Exception as e:



        st.session_state["status"] = (

            f"ARM error: {e}"

        )





def disarm():

    try:

        Bridge.call(

            "disarm_controller"

        )



        st.session_state["status"] = (

            "DISARM command sent"

        )



    except Exception as e:



        st.session_state["status"] = (

            f"DISARM error: {e}"

        )





def safe():

    try:

        Bridge.call(

            "safe_controller"

        )



        st.session_state["status"] = (

            "SAFE command sent"

        )



    except Exception as e:



        st.session_state["status"] = (

            f"SAFE error: {e}"

        )





def level():

    try:

        Bridge.call(

            "level_controller"

        )



        st.session_state["status"] = (

            "LEVEL command sent"

        )



    except Exception as e:



        st.session_state["status"] = (

            f"LEVEL error: {e}"

        )





def center_controls():

    st.session_state["roll"] = 1500

    st.session_state["pitch"] = 1500

    st.session_state["throttle"] = 1000

    st.session_state["yaw"] = 1500



    send_control()







# ============================================================

# OPTIONAL PID TUNER CONTROLS

# ============================================================



def pid_tuner_command(command, success_message):

    try:

        result = Bridge.call(command)

        st.session_state["bridge_ok"] = True

        st.session_state["status"] = success_message

        return result

    except Exception as e:

        st.session_state["bridge_ok"] = False

        st.session_state["status"] = f"PID tuner error: {e}"

        return None





def start_pid_tuner():

    pid_tuner_command(

        "pid_tuner_start",

        "Optional PID tuner start command sent",

    )





def stop_pid_tuner():

    pid_tuner_command(

        "pid_tuner_stop",

        "PID tuner stopped; original PID gains restored",

    )





def save_pid_tuner():

    pid_tuner_command(

        "pid_tuner_save",

        "Save command sent. Check the Arduino log for the approved gain profile.",

    )





def discard_pid_tuner():

    pid_tuner_command(

        "pid_tuner_discard",

        "Candidate gains discarded; original PID gains restored",

    )





def refresh_pid_tuner_status():

    try:

        value = Bridge.call("pid_tuner_status")

        st.session_state["pid_tuner_status"] = bridge_bool(value)

        st.session_state["bridge_ok"] = True

    except Exception as e:

        st.session_state["pid_tuner_status"] = None

        st.session_state["bridge_ok"] = False

        st.session_state["status"] = f"PID tuner status error: {e}"





# ============================================================

# STAGE 1

# CALIBRATION

# ============================================================



if not st.session_state["flight_page"]:



    st.markdown(

        """

        <div class="step-title">

            STEP 1 — IMU CALIBRATION

        </div>

        """,

        unsafe_allow_html=True,

    )





    st.markdown(

        """

        <div class="warning-box">

            Keep the aircraft completely still and level.

            PROPS MUST BE OFF during calibration.

        </div>

        """,

        unsafe_allow_html=True,

    )





    # --------------------------------------------------------

    # Read MCU calibration state

    # --------------------------------------------------------



    calibration_done = (

        get_calibration_status()

    )





    # --------------------------------------------------------

    # Bridge state

    # --------------------------------------------------------



    if st.session_state["bridge_ok"]:



        st.success(

            "STM32 Bridge connected"

        )



    else:



        st.warning(

            "Waiting for STM32 Bridge..."

        )





    # --------------------------------------------------------

    # Calibration sequence

    # --------------------------------------------------------



    st.subheader(

        "Calibration sequence"

    )





    steps = [

        "MPU6050 initialization",

        "Normal IMU calibration",

        "Automatic fallback to old 1000-sample calibration if required",

        "Attitude reset",

        "PID reset",

        "Calibration complete",

    ]





    for index, step in enumerate(

        steps,

        start=1

    ):



        st.write(

            f"{index}. {step}"

        )



        if index != len(steps):



            st.write("↓")





    # --------------------------------------------------------

    # Progress

    # --------------------------------------------------------



    if calibration_done:



        st.progress(

            1.0

        )



        st.markdown(

            """

            <div class="success-box">

                ✓ CALIBRATION COMPLETE

            </div>

            """,

            unsafe_allow_html=True,

        )





        st.session_state["status"] = (

            "Calibration complete"

        )





        # ----------------------------------------------------

        # Move permanently to flight page for this session.

        # ----------------------------------------------------



        st.session_state[

            "flight_page"

        ] = True



        time.sleep(0.5)



        st.rerun()





    else:



        # The actual MCU calibration takes time.

        # This visual is intentionally indeterminate.



        st.progress(

            0.45

        )





        st.caption(

            "CALIBRATING — DO NOT MOVE THE AIRCRAFT"

        )





        st.markdown(

            """

            <div class="locked-box">

                🔒 ARMING LOCKED

                <br><br>

                The ARM controls are unavailable until

                the STM32 reports that calibration is complete.

            </div>

            """,

            unsafe_allow_html=True,

        )





        if st.session_state["bridge_ok"]:



            st.caption(

                "STM32 calibration is running..."

            )



        else:



            st.caption(

                "Waiting for the STM32 calibration state..."

            )





        # ----------------------------------------------------

        # Poll MCU.

        # ----------------------------------------------------



        time.sleep(0.5)



        st.rerun()





# ============================================================

# STAGE 2

# ARMING / FLIGHT CONTROL

# ============================================================



else:



    st.markdown(

        """

        <div class="step-title">

            STEP 2 — ARMING & FLIGHT CONTROL

        </div>

        """,

        unsafe_allow_html=True,

    )





    # --------------------------------------------------------

    # Calibration is complete.

    # --------------------------------------------------------



    st.success(

        "✓ IMU calibration complete — ARM controls unlocked"

    )





    # --------------------------------------------------------

    # Current armed state

    # --------------------------------------------------------



    armed = get_armed_status()





    if armed:



        st.success(

            "🟢 ARMED"

        )



    else:



        st.info(

            "⚪ DISARMED"

        )





    # ========================================================

    # ARMING CONTROLS

    # ========================================================



    st.subheader(

        "Controller safety"

    )





    col1, col2, col3, col4 = st.columns(4)





    with col1:



        st.button(

            "🔴 ARM",

            use_container_width=True,

            on_click=arm,

        )





    with col2:



        st.button(

            "⚫ DISARM",

            use_container_width=True,

            on_click=disarm,

        )





    with col3:



        st.button(

            "🛑 SAFE",

            use_container_width=True,

            on_click=safe,

        )





    with col4:



        st.button(

            "LEVEL",

            use_container_width=True,

            on_click=level,

        )





    # ========================================================

    # RC CONTROLS

    # ========================================================



    st.subheader(

        "RC / Flight Controls"

    )





    c1, c2, c3, c4 = st.columns(4)





    with c1:



        st.slider(

            "Roll",

            min_value=1000,

            max_value=2000,

            key="roll",

            on_change=send_control,

        )





    with c2:



        st.slider(

            "Pitch",

            min_value=1000,

            max_value=2000,

            key="pitch",

            on_change=send_control,

        )





    with c3:



        st.slider(

            "Throttle",

            min_value=1000,

            max_value=2000,

            key="throttle",

            on_change=send_control,

        )





    with c4:



        st.slider(

            "Yaw",

            min_value=1000,

            max_value=2000,

            key="yaw",

            on_change=send_control,

        )





    st.button(

        "CENTER CONTROLS",

        use_container_width=True,

        on_click=center_controls,

    )





    # ========================================================

    # OPTIONAL PID AUTO-TUNER

    # ========================================================



    st.subheader("Optional PID auto-tuner")



    st.warning(

        "Experimental. Keep props OFF for initial software testing. "

        "The tuner is disabled by default on the controller and only "

        "changes bounded roll/pitch gains. It is not a guarantee of safe flight."

    )



    tuner_col1, tuner_col2, tuner_col3, tuner_col4, tuner_col5 = st.columns(5)



    with tuner_col1:

        st.button(

            "START TUNER",

            use_container_width=True,

            on_click=start_pid_tuner,

        )



    with tuner_col2:

        st.button(

            "STOP / REVERT",

            use_container_width=True,

            on_click=stop_pid_tuner,

        )



    with tuner_col3:

        st.button(

            "SAVE CANDIDATE",

            use_container_width=True,

            on_click=save_pid_tuner,

        )



    with tuner_col4:

        st.button(

            "DISCARD CANDIDATE",

            use_container_width=True,

            on_click=discard_pid_tuner,

        )



    with tuner_col5:

        st.button(

            "REFRESH STATUS",

            use_container_width=True,

            on_click=refresh_pid_tuner_status,

        )



    tuner_status = st.session_state.get("pid_tuner_status", None)

    if tuner_status is True:

        st.info("Controller reports: PID tuner enabled")

    elif tuner_status is False:

        st.caption("Controller reports: PID tuner disabled")

    else:

        st.caption("PID tuner status not queried yet; click REFRESH STATUS.")



    st.caption(

        "START requires the controller's calibration and arming conditions. "

        "SAVE approves the current candidate for this runtime session only; "

        "it does not persist across reboot. STOP / REVERT and DISCARD restore "

        "the protected original baseline."

    )





    # ========================================================

    # MOTOR LAYOUT

    # ========================================================



    st.subheader(

        "Quad-X Motor Layout"

    )





    left, right = st.columns(2)





    with left:



        st.markdown(

            """

            <div class="motor-box">

                M1 — D9<br>

                FRONT LEFT<br>

                CW

            </div>

            """,

            unsafe_allow_html=True,

        )





    with right:



        st.markdown(

            """

            <div class="motor-box">

                M2 — D3<br>

                FRONT RIGHT<br>

                CCW

            </div>

            """,

            unsafe_allow_html=True,

        )





    st.write("")





    left, right = st.columns(2)





    with left:



        st.markdown(

            """

            <div class="motor-box">

                M4 — D6<br>

                REAR LEFT<br>

                CCW

            </div>

            """,

            unsafe_allow_html=True,

        )





    with right:



        st.markdown(

            """

            <div class="motor-box">

                M3 — D5<br>

                REAR RIGHT<br>

                CW

            </div>

            """,

            unsafe_allow_html=True,

        )





    # ========================================================

    # CURRENT CONTROL VALUES

    # ========================================================



    st.subheader(

        "Current control values"

    )





    v1, v2, v3, v4 = st.columns(4)





    with v1:



        st.metric(

            "Roll",

            st.session_state["roll"]

        )





    with v2:



        st.metric(

            "Pitch",

            st.session_state["pitch"]

        )





    with v3:



        st.metric(

            "Throttle",

            st.session_state["throttle"]

        )





    with v4:



        st.metric(

            "Yaw",

            st.session_state["yaw"]

        )





    # ========================================================

    # MIXER INFORMATION

    # ========================================================



    st.subheader(

        "Quad-X Mixer"

    )





    st.code(

        """

M1 = throttle + roll + pitch + yaw



M2 = throttle - roll + pitch - yaw



M3 = throttle - roll - pitch + yaw



M4 = throttle + roll - pitch - yaw

        """,

        language="text",

    )





    # ========================================================

    # CONTROLLER LOGIC

    # ========================================================



    st.subheader(

        "Controller logic"

    )





    st.markdown(

        """

        **Attitude control**



        - MPU6050 gyro + accelerometer

        - Complementary filter

        - Outer angle loop

        - Inner rate PID loop

        - Quad-X mixer



        **Recovery**



        - Above approximately 30° tilt, the controller

          commands level attitude.

        - The controller does not automatically disarm

          at 60°.



        **Throttle**



        - 1000–1050 µs command keeps the motors at

          armed idle.

        - Armed motor minimum is 1100 µs.

        """

    )





    # ========================================================

    # ESC CONFIG

    # ========================================================



    st.subheader(

        "ESC configuration"

    )





    st.code(

        """

PWM frequency: 500 Hz

PWM period:    2000 us



ESC minimum:   1000 us

ESC idle:      1100 us

ESC maximum:   2000 us



PWM resolution: 12 bit

        """,

        language="text",

    )





    # ========================================================

    # BRIDGE STATUS

    # ========================================================



    st.subheader(

        "Bridge status"

    )





    if st.session_state["bridge_ok"]:



        st.success(

            "Bridge communication OK"

        )



    else:



        st.error(

            st.session_state["status"]

        )





    # ========================================================

    # SAFETY

    # ========================================================



    st.warning(

        "PROPS MUST REMAIN OFF during software and motor "

        "bench testing. Never arm with people near the "

        "propellers."

    )