// XR_BD_body_tracking probe.
//
// Purpose: answer two questions empirically on-device:
//   1. Does a PICO OpenXR session + XR_BD_body_tracking yield live joint poses
//      (pelvis/knees/ankles) while the 5 Motion Trackers are on?
//   2. Does that session SURVIVE losing focus (e.g. Steam Link takes over)?
//      Every session-state transition is logged, so launching Steam Link while
//      this runs tells us whether backend B can coexist with streaming.
//
// Runs entirely from a background thread started by ProbeActivity; logs to
// logcat tag "XrProbe".

#include <jni.h>

#include <android/native_window.h>
#include <android/native_window_jni.h>
#include <android/log.h>

#include <EGL/egl.h>
#include <GLES3/gl3.h>

#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "XrProbe", __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, "XrProbe", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "XrProbe", __VA_ARGS__)

namespace {

std::atomic<bool> g_running{false};
std::thread g_thread;
JavaVM* g_vm = nullptr;

// Latest located frame, exported to Kotlin via nativePoll() so the sender
// service can packetize it (single wire-format implementation in Kotlin).
// Flat float layout (54 floats), see OpenXrNative.kt:
//   [0]      seq
//   [1]      headValid (1/0)
//   [2..8]   head px py pz qw qx qy qz   (stage space)
//   [9+i*9]  tracker i: px py pz qw qx qy qz conf status   (i = 0..4)
struct SharedFrame {
    uint32_t seq = 0;           // increments on every successfully located frame
    bool headValid = false;
    float head[7] = {};         // px py pz qw qx qy qz (stage space)
    float trackers[6][7] = {};  // px py pz qw qx qy qz, wire order
    float conf[6] = {};         // 0 ok, 1 limited, 2 invalid
};
std::mutex g_frameMutex;
SharedFrame g_frame;
std::atomic<bool> g_probeRunning{false};  // true while RunProbe thread lives

// Wire order matching Protocol.kt / MockPoseBackend:
//   1 waist(pelvis) 2 L shin(L knee) 3 R shin(R knee)
//   4 L thigh(L hip) 5 R thigh(R hip) 6 chest(SPINE2)
//
// PICO stores each BONE's pose in its PARENT joint (official docs: "a bone
// is a rigid part between two joints, and its pose is stored in the parent
// joint"): the thigh is the HIP->KNEE bone (pose in LEFT_HIP), the shin is
// the KNEE->ANKLE bone (pose in LEFT_KNEE). Using the KNEE joint for the
// thigh tracker shipped the SHIN pose as the thigh, which made SlimeVR's
// upper/lower leg bones move together (no visible knee bend).
constexpr XrBodyJointBD kWireJoints[] = {
    XR_BODY_JOINT_PELVIS_BD,
    XR_BODY_JOINT_LEFT_KNEE_BD,
    XR_BODY_JOINT_RIGHT_KNEE_BD,
    XR_BODY_JOINT_LEFT_HIP_BD,
    XR_BODY_JOINT_RIGHT_HIP_BD,
    XR_BODY_JOINT_SPINE2_BD,
};

const char* SessionStateName(XrSessionState s) {
    switch (s) {
        case XR_SESSION_STATE_UNKNOWN: return "UNKNOWN";
        case XR_SESSION_STATE_IDLE: return "IDLE";
        case XR_SESSION_STATE_READY: return "READY";
        case XR_SESSION_STATE_SYNCHRONIZED: return "SYNCHRONIZED";
        case XR_SESSION_STATE_VISIBLE: return "VISIBLE";
        case XR_SESSION_STATE_FOCUSED: return "FOCUSED";
        case XR_SESSION_STATE_STOPPING: return "STOPPING";
        case XR_SESSION_STATE_EXITING: return "EXITING";
        case XR_SESSION_STATE_LOSS_PENDING: return "LOSS_PENDING";
        default: return "?";
    }
}

XrPosef IdentityPose() {
    XrPosef p{};
    p.orientation.w = 1.f;
    return p;
}

// Joints echoed in the probe's 1 Hz status log.
constexpr XrBodyJointBD kTrackedJoints[] = {
    XR_BODY_JOINT_PELVIS_BD,
    XR_BODY_JOINT_LEFT_HIP_BD,
    XR_BODY_JOINT_RIGHT_HIP_BD,
    XR_BODY_JOINT_LEFT_KNEE_BD,
    XR_BODY_JOINT_RIGHT_KNEE_BD,
    XR_BODY_JOINT_LEFT_ANKLE_BD,
    XR_BODY_JOINT_RIGHT_ANKLE_BD,
    XR_BODY_JOINT_SPINE2_BD,
};
constexpr const char* kJointNames[] = {
    "pelvis", "L_hip", "R_hip", "L_knee", "R_knee", "L_ankle", "R_ankle",
    "spine2",
};

void RunProbe(ANativeWindow* window, jobject appContext) {
    using clock = std::chrono::steady_clock;

    // ---- 1. Loader init (must precede xrCreateInstance on Android) --------
    {
        PFN_xrInitializeLoaderKHR initLoader = nullptr;
        xrGetInstanceProcAddr(XR_NULL_HANDLE, "xrInitializeLoaderKHR",
                              reinterpret_cast<PFN_xrVoidFunction*>(&initLoader));
        if (initLoader && g_vm) {
            XrLoaderInitInfoAndroidKHR loaderInfo{XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};
            loaderInfo.applicationVM = g_vm;
            loaderInfo.applicationContext = appContext;
            XrResult lr = initLoader(
                reinterpret_cast<const XrLoaderInitInfoBaseHeaderKHR*>(&loaderInfo));
            LOGI("xrInitializeLoaderKHR -> %d", static_cast<int>(lr));
        } else {
            LOGW("xrInitializeLoaderKHR unavailable (vm=%p fn=%p)",
                 static_cast<void*>(g_vm), reinterpret_cast<void*>(initLoader));
        }
    }

    // ---- 2. EGL context + window surface ---------------------------------
    EGLDisplay display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    EGLint major = 0, minor = 0;
    if (display == EGL_NO_DISPLAY || !eglInitialize(display, &major, &minor)) {
        LOGE("eglInitialize failed: 0x%x", eglGetError());
        return;
    }
    eglBindAPI(EGL_OPENGL_ES_API);

    // Pbuffer surface: the OpenXR graphics binding only shares
    // display/config/context, so no window is needed. This lets the session
    // live in a foreground service (no Activity, immune to activity teardown
    // and app-freezing while Steam Link is in front).
    EGLint configAttr[] = {
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
        EGL_NONE,
    };
    EGLConfig config = nullptr;
    EGLint numConfigs = 0;
    if (!eglChooseConfig(display, configAttr, &config, 1, &numConfigs) ||
        numConfigs < 1) {
        LOGE("eglChooseConfig failed: 0x%x", eglGetError());
        eglTerminate(display);
        return;
    }

    EGLint ctxAttr[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    EGLContext context =
        eglCreateContext(display, config, EGL_NO_CONTEXT, ctxAttr);
    EGLint pbufAttr[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
    EGLSurface surface = eglCreatePbufferSurface(display, config, pbufAttr);
    if (context == EGL_NO_CONTEXT || surface == EGL_NO_SURFACE) {
        LOGE("EGL pbuffer/context failed: ctx=0x%x surf=0x%x err=0x%x",
             static_cast<unsigned>(reinterpret_cast<uintptr_t>(context)),
             static_cast<unsigned>(reinterpret_cast<uintptr_t>(surface)),
             eglGetError());
        if (context != EGL_NO_CONTEXT) eglDestroyContext(display, context);
        eglTerminate(display);
        return;
    }
    if (!eglMakeCurrent(display, surface, surface, context)) {
        LOGE("eglMakeCurrent failed: 0x%x", eglGetError());
        eglDestroySurface(display, surface);
        eglDestroyContext(display, context);
        eglTerminate(display);
        return;
    }
    LOGI("EGL ready: %d.%d", major, minor);

    // ---- 3. Instance + extensions ----------------------------------------
    uint32_t extCount = 0;
    xrEnumerateInstanceExtensionProperties(nullptr, 0, &extCount, nullptr);
    std::vector<XrExtensionProperties> exts(
        extCount, {XR_TYPE_EXTENSION_PROPERTIES});
    if (extCount > 0) {
        xrEnumerateInstanceExtensionProperties(nullptr, extCount, &extCount,
                                               exts.data());
    }
    bool hasBodyTracking = false;
    bool hasGlesEnable = false;
    bool hasAndroidCreate = false;
    for (const auto& e : exts) {
        LOGI("ext: %s (v%d)", e.extensionName, e.extensionVersion);
        if (std::strcmp(e.extensionName, XR_BD_BODY_TRACKING_EXTENSION_NAME) == 0)
            hasBodyTracking = true;
        if (std::strcmp(e.extensionName, XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME) == 0)
            hasGlesEnable = true;
        if (std::strcmp(e.extensionName, XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME) == 0)
            hasAndroidCreate = true;
    }
    LOGI("XR_BD_body_tracking: %d, GLES enable: %d, android_create_instance: %d",
         hasBodyTracking ? 1 : 0, hasGlesEnable ? 1 : 0, hasAndroidCreate ? 1 : 0);

    std::vector<const char*> enabledExts;
    if (hasAndroidCreate)
        enabledExts.push_back(XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME);
    if (hasGlesEnable) enabledExts.push_back(XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME);
    if (hasBodyTracking) enabledExts.push_back(XR_BD_BODY_TRACKING_EXTENSION_NAME);

    XrApplicationInfo appInfo{};
    std::strncpy(appInfo.applicationName, "XrProbe", XR_MAX_APPLICATION_NAME_SIZE - 1);
    std::strncpy(appInfo.engineName, "XrProbe", XR_MAX_ENGINE_NAME_SIZE - 1);
    appInfo.engineVersion = 1;
    appInfo.apiVersion = XR_API_VERSION_1_0;

    // PICO's runtime rejects xrCreateInstance unless the Android VM + Activity
    // are passed via XR_KHR_android_create_instance.
    XrInstanceCreateInfoAndroidKHR androidInfo{
        XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
    androidInfo.applicationVM = g_vm;
    androidInfo.applicationActivity = appContext;

    XrInstanceCreateInfo instanceInfo{XR_TYPE_INSTANCE_CREATE_INFO};
    instanceInfo.next = &androidInfo;
    instanceInfo.applicationInfo = appInfo;
    instanceInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExts.size());
    instanceInfo.enabledExtensionNames = enabledExts.data();

    XrInstance instance = XR_NULL_HANDLE;
    XrResult r = xrCreateInstance(&instanceInfo, &instance);
    LOGI("xrCreateInstance(%zu exts) -> %d", enabledExts.size(),
         static_cast<int>(r));
    if (r != XR_SUCCESS && enabledExts.size() > 1) {
        // Retry with only the Android-create extension to isolate failures.
        enabledExts.resize(hasAndroidCreate ? 1 : 0);
        instanceInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExts.size());
        instanceInfo.enabledExtensionNames =
            enabledExts.empty() ? nullptr : enabledExts.data();
        r = xrCreateInstance(&instanceInfo, &instance);
        LOGI("xrCreateInstance(android only) -> %d", static_cast<int>(r));
    }
    if (r != XR_SUCCESS) {
        LOGE("xrCreateInstance failed: %d", static_cast<int>(r));
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        eglDestroySurface(display, surface);
        eglDestroyContext(display, context);
        eglTerminate(display);
        return;
    }

    // ---- 4. System + body tracking support -------------------------------
    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XrSystemGetInfo systemInfo{XR_TYPE_SYSTEM_GET_INFO};
    systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    r = xrGetSystem(instance, &systemInfo, &systemId);
    if (r != XR_SUCCESS) {
        LOGE("xrGetSystem failed: %d", static_cast<int>(r));
        xrDestroyInstance(instance);
        return;
    }

    XrSystemBodyTrackingPropertiesBD bodyProps{
        XR_TYPE_SYSTEM_BODY_TRACKING_PROPERTIES_BD};
    XrSystemProperties sysProps{XR_TYPE_SYSTEM_PROPERTIES};
    sysProps.next = &bodyProps;
    xrGetSystemProperties(instance, systemId, &sysProps);
    LOGI("system: %s, supportsBodyTracking=%d", sysProps.systemName,
         bodyProps.supportsBodyTracking ? 1 : 0);

    PFN_xrGetOpenGLESGraphicsRequirementsKHR getGlesReqs = nullptr;
    xrGetInstanceProcAddr(
        instance, "xrGetOpenGLESGraphicsRequirementsKHR",
        reinterpret_cast<PFN_xrVoidFunction*>(&getGlesReqs));
    if (getGlesReqs) {
        XrGraphicsRequirementsOpenGLESKHR reqs{
            XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
        if (getGlesReqs(instance, systemId, &reqs) == XR_SUCCESS) {
            LOGI("GLES requirements: min 0x%llx max 0x%llx",
                 static_cast<unsigned long long>(reqs.minApiVersionSupported),
                 static_cast<unsigned long long>(reqs.maxApiVersionSupported));
        }
    }

    // ---- 5. Session (GLES graphics binding) ------------------------------
    XrGraphicsBindingOpenGLESAndroidKHR binding{
        XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
    binding.display = display;
    binding.config = config;
    binding.context = context;

    XrSessionCreateInfo sessionInfo{XR_TYPE_SESSION_CREATE_INFO};
    sessionInfo.next = &binding;
    sessionInfo.systemId = systemId;
    XrSession session = XR_NULL_HANDLE;
    r = xrCreateSession(instance, &sessionInfo, &session);
    if (r != XR_SUCCESS) {
        LOGE("xrCreateSession failed: %d", static_cast<int>(r));
        xrDestroyInstance(instance);
        return;
    }
    LOGI("session created");

    // ---- 6. Reference space (prefer STAGE/floor, fall back to LOCAL) -----
    XrSpace space = XR_NULL_HANDLE;
    for (XrReferenceSpaceType type : {XR_REFERENCE_SPACE_TYPE_STAGE,
                                      XR_REFERENCE_SPACE_TYPE_LOCAL}) {
        XrReferenceSpaceCreateInfo rsInfo{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        rsInfo.referenceSpaceType = type;
        rsInfo.poseInReferenceSpace = IdentityPose();
        XrResult sr = xrCreateReferenceSpace(session, &rsInfo, &space);
        LOGI("xrCreateReferenceSpace(%d) -> %d", static_cast<int>(type),
             static_cast<int>(sr));
        if (sr == XR_SUCCESS) break;
        space = XR_NULL_HANDLE;
    }
    if (space == XR_NULL_HANDLE) {
        LOGE("no reference space available");
        xrDestroySession(session);
        xrDestroyInstance(instance);
        return;
    }

    // VIEW space -> head pose in stage space (used by the PC's head-align).
    XrSpace viewSpace = XR_NULL_HANDLE;
    {
        XrReferenceSpaceCreateInfo vsInfo{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        vsInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
        vsInfo.poseInReferenceSpace = IdentityPose();
        XrResult vsr = xrCreateReferenceSpace(session, &vsInfo, &viewSpace);
        LOGI("xrCreateReferenceSpace(VIEW) -> %d", static_cast<int>(vsr));
        if (vsr != XR_SUCCESS) viewSpace = XR_NULL_HANDLE;
    }

    // ---- 7. Session state machine + frame loop ---------------------------
    bool sessionRunning = false;
    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    XrBodyTrackerBD bodyTracker = XR_NULL_HANDLE;
    bool bodyTrackerCreated = false;

    PFN_xrCreateBodyTrackerBD createBodyTracker = nullptr;
    PFN_xrLocateBodyJointsBD locateBodyJoints = nullptr;
    PFN_xrGetBodyTrackingStateBD getBodyTrackingState = nullptr;
    xrGetInstanceProcAddr(instance, "xrCreateBodyTrackerBD",
                          reinterpret_cast<PFN_xrVoidFunction*>(&createBodyTracker));
    xrGetInstanceProcAddr(instance, "xrLocateBodyJointsBD",
                          reinterpret_cast<PFN_xrVoidFunction*>(&locateBodyJoints));
    xrGetInstanceProcAddr(instance, "xrGetBodyTrackingStateBD",
                          reinterpret_cast<PFN_xrVoidFunction*>(&getBodyTrackingState));
    LOGI("body fns: create=%p locate=%p state=%p",
         reinterpret_cast<void*>(createBodyTracker),
         reinterpret_cast<void*>(locateBodyJoints),
         reinterpret_cast<void*>(getBodyTrackingState));

    std::vector<XrBodyJointLocationBD> joints(XR_BODY_JOINT_COUNT_BD);
    auto lastLog = clock::now() - std::chrono::seconds(2);
    uint64_t frameCount = 0;
    uint32_t lastState = static_cast<uint32_t>(XR_SESSION_STATE_UNKNOWN);
    XrTime lastDisplayTime = 0;   // last predicted display time we pumped
    auto lastCreateTry = clock::now() - std::chrono::seconds(10);

    // Locate the skeleton and publish it into the shared frame. This takes no
    // session parameter, so it can run both while the session pumps frames and
    // while it is paused (IDLE) because another VR app owns focus — as long as
    // PICO's system-side algorithm keeps computing the skeleton.
    auto locateIntoFrame = [&](XrTime t, XrBodyJointLocationsBD& locations) -> XrResult {
        XrBodyJointsLocateInfoBD locateInfo{XR_TYPE_BODY_JOINTS_LOCATE_INFO_BD};
        locateInfo.baseSpace = space;
        locateInfo.time = t;
        XrResult lr = locateBodyJoints(bodyTracker, &locateInfo, &locations);
        if (lr != XR_SUCCESS) return lr;

        // Head pose in stage space for the PC-side head-align mode.
        XrPosef headPose{};
        bool headOk = false;
        if (viewSpace) {
            XrSpaceLocation hl{XR_TYPE_SPACE_LOCATION};
            if (xrLocateSpace(viewSpace, space, t, &hl) == XR_SUCCESS &&
                (hl.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT)) {
                headPose = hl.pose;
                headOk = true;
            }
        }

        std::lock_guard<std::mutex> lk(g_frameMutex);
        g_frame.headValid = headOk;
        g_frame.head[0] = headPose.position.x;
        g_frame.head[1] = headPose.position.y;
        g_frame.head[2] = headPose.position.z;
        g_frame.head[3] = headPose.orientation.w;
        g_frame.head[4] = headPose.orientation.x;
        g_frame.head[5] = headPose.orientation.y;
        g_frame.head[6] = headPose.orientation.z;
        for (size_t i = 0; i < std::size(kWireJoints); ++i) {
            const auto& jl = joints[kWireJoints[i]];
            const bool posOk =
                (jl.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
            const bool rotOk =
                (jl.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) != 0;
            g_frame.trackers[i][0] = jl.pose.position.x;
            g_frame.trackers[i][1] = jl.pose.position.y;
            g_frame.trackers[i][2] = jl.pose.position.z;
            g_frame.trackers[i][3] = jl.pose.orientation.w;
            g_frame.trackers[i][4] = jl.pose.orientation.x;
            g_frame.trackers[i][5] = jl.pose.orientation.y;
            g_frame.trackers[i][6] = jl.pose.orientation.z;
            g_frame.conf[i] =
                (posOk && rotOk) ? 0.f : (posOk || rotOk) ? 1.f : 2.f;
        }
        g_frame.seq++;
        return lr;
    };

    while (g_running) {
        // Events
        XrEventDataBuffer eventData{XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(instance, &eventData) == XR_SUCCESS) {
            if (eventData.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
                auto* ev = reinterpret_cast<XrEventDataSessionStateChanged*>(
                    &eventData);
                LOGI("session state: %s -> %s", SessionStateName(state),
                     SessionStateName(ev->state));
                state = ev->state;

                if (state == XR_SESSION_STATE_READY && !sessionRunning) {
                    XrSessionBeginInfo beginInfo{XR_TYPE_SESSION_BEGIN_INFO};
                    beginInfo.primaryViewConfigurationType =
                        XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                    XrResult br = xrBeginSession(session, &beginInfo);
                    LOGI("xrBeginSession -> %d", static_cast<int>(br));
                    sessionRunning = (br == XR_SUCCESS);
                } else if (state == XR_SESSION_STATE_STOPPING) {
                    XrResult er = xrEndSession(session);
                    LOGI("xrEndSession -> %d", static_cast<int>(er));
                    sessionRunning = false;
                } else if (state == XR_SESSION_STATE_EXITING ||
                           state == XR_SESSION_STATE_LOSS_PENDING) {
                    g_running = false;
                }
            }
            eventData = {XR_TYPE_EVENT_DATA_BUFFER};
        }

        // Body tracking is instance-level: the tracker does not need a running
        // session, so create it as soon as the session object exists and keep
        // retrying until PICO accepts it.
        if (!bodyTracker && createBodyTracker &&
            clock::now() - lastCreateTry >= std::chrono::seconds(1)) {
            lastCreateTry = clock::now();
            XrBodyTrackerCreateInfoBD ctInfo{XR_TYPE_BODY_TRACKER_CREATE_INFO_BD};
            ctInfo.jointSet = XR_BODY_JOINT_SET_FULL_BODY_JOINTS_BD;
            XrResult cbr = createBodyTracker(session, &ctInfo, &bodyTracker);
            if (cbr != XR_SUCCESS) bodyTracker = XR_NULL_HANDLE;
            if (!bodyTrackerCreated || cbr == XR_SUCCESS) {
                LOGI("xrCreateBodyTrackerBD -> %d (tracker=%p)",
                     static_cast<int>(cbr), reinterpret_cast<void*>(bodyTracker));
            }
            bodyTrackerCreated = true;
        }

        // Pump frames as soon as the session is running: PICO (like most
        // runtimes) only advances READY -> SYNCHRONIZED -> VISIBLE -> FOCUSED
        // while the app calls xrWaitFrame/xrBeginFrame/xrEndFrame.
        if (!sessionRunning ||
            state == XR_SESSION_STATE_IDLE ||
            state == XR_SESSION_STATE_STOPPING ||
            state == XR_SESSION_STATE_EXITING ||
            state == XR_SESSION_STATE_LOSS_PENDING) {
            // Paused because another VR app (Steam Link) owns focus. The
            // locate call needs no session, so keep streaming the system-side
            // skeleton for as long as PICO serves it.
            if (bodyTracker && locateBodyJoints && lastDisplayTime) {
                XrBodyJointLocationsBD locations{XR_TYPE_BODY_JOINT_LOCATIONS_BD};
                locations.jointLocationCount = XR_BODY_JOINT_COUNT_BD;
                locations.jointLocations = joints.data();
                XrResult lr = locateIntoFrame(lastDisplayTime, locations);
                auto now = clock::now();
                if (now - lastLog >= std::chrono::seconds(1)) {
                    lastLog = now;
                    bool headOk;
                    {
                        std::lock_guard<std::mutex> lk(g_frameMutex);
                        headOk = g_frame.headValid;
                    }
                    LOGI("paused locate -> %d, allTracked=%d, head=%d, frames=%llu",
                         static_cast<int>(lr),
                         locations.allJointPosesTracked ? 1 : 0, headOk ? 1 : 0,
                         static_cast<unsigned long long>(frameCount));
                    if (lr == XR_SUCCESS) {
                        for (size_t i = 0; i < std::size(kTrackedJoints); ++i) {
                            const auto& jl = joints[kTrackedJoints[i]];
                            bool valid = (jl.locationFlags &
                                          XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
                            LOGI("  %-7s valid=%d pos=(%.3f, %.3f, %.3f)",
                                 kJointNames[i], valid ? 1 : 0,
                                 jl.pose.position.x, jl.pose.position.y,
                                 jl.pose.position.z);
                        }
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }

        // Frame loop (required while session runs; no layers submitted).
        XrFrameState frameState{XR_TYPE_FRAME_STATE};
        XrResult wr = xrWaitFrame(session, nullptr, &frameState);
        if (wr != XR_SUCCESS) {
            LOGW("xrWaitFrame -> %d", static_cast<int>(wr));
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        xrBeginFrame(session, nullptr);

        if (frameState.shouldRender) {
            // Pbuffer: nothing to present; skip the swap.
        }

        XrFrameEndInfo endInfo{XR_TYPE_FRAME_END_INFO};
        endInfo.displayTime = frameState.predictedDisplayTime;
        endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        endInfo.layerCount = 0;
        endInfo.layers = nullptr;
        xrEndFrame(session, &endInfo);
        frameCount++;
        lastDisplayTime = frameState.predictedDisplayTime;

        // Locate joints at the predicted display time.
        if (bodyTracker && locateBodyJoints && frameState.predictedDisplayTime) {
            XrBodyJointLocationsBD locations{XR_TYPE_BODY_JOINT_LOCATIONS_BD};
            locations.jointLocationCount = XR_BODY_JOINT_COUNT_BD;
            locations.jointLocations = joints.data();
            XrResult lr = locateIntoFrame(frameState.predictedDisplayTime, locations);

            auto now = clock::now();
            if (now - lastLog >= std::chrono::seconds(1)) {
                lastLog = now;

                int btStatus = -1, btError = -1, btCall = -999;
                if (getBodyTrackingState && bodyTracker) {
                    // PICO's runtime expects the BODY TRACKER handle here even
                    // though the official header declares XrSession (the wiki
                    // documented the original PICO signature). Try both.
                    auto statusFn = reinterpret_cast<XrResult (*)(XrBodyTrackerBD,
                                                                 XrBodyTrackingStateBD*)>(
                        reinterpret_cast<void*>(getBodyTrackingState));
                    XrBodyTrackingStateBD btState{XR_TYPE_BODY_TRACKING_STATE_BD};
                    btCall = static_cast<int>(statusFn(bodyTracker, &btState));
                    if (btCall != 0) {
                        btCall = static_cast<int>(getBodyTrackingState(session, &btState));
                    }
                    if (btCall == 0) {
                        btStatus = static_cast<int>(btState.status);
                        btError = static_cast<int>(btState.message);
                    }
                }

                LOGI("locate -> %d, allTracked=%d, btCall=%d btStatus=%d btErr=%d, frames=%llu",
                     static_cast<int>(lr),
                     locations.allJointPosesTracked ? 1 : 0, btCall, btStatus, btError,
                     static_cast<unsigned long long>(frameCount));
                if (lr == XR_SUCCESS) {
                    for (size_t i = 0; i < std::size(kTrackedJoints); ++i) {
                        const auto& jl = joints[kTrackedJoints[i]];
                        bool valid = (jl.locationFlags &
                                      XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
                        LOGI("  %-7s valid=%d pos=(%.3f, %.3f, %.3f)",
                             kJointNames[i], valid ? 1 : 0,
                             jl.pose.position.x, jl.pose.position.y,
                             jl.pose.position.z);
                    }
                }
                uint32_t st = static_cast<uint32_t>(state);
                if (st != lastState) {
                    LOGI("  (state now %s)", SessionStateName(state));
                    lastState = st;
                }
            }
        }
    }

    // ---- 8. Teardown ------------------------------------------------------
    LOGI("shutting down after %llu frames",
         static_cast<unsigned long long>(frameCount));
    if (bodyTracker) {
        PFN_xrDestroyBodyTrackerBD destroyBodyTracker = nullptr;
        xrGetInstanceProcAddr(instance, "xrDestroyBodyTrackerBD",
                              reinterpret_cast<PFN_xrVoidFunction*>(
                                  &destroyBodyTracker));
        if (destroyBodyTracker) destroyBodyTracker(bodyTracker);
    }
    if (sessionRunning) xrEndSession(session);
    if (viewSpace) xrDestroySpace(viewSpace);
    xrDestroySpace(space);
    xrDestroySession(session);
    xrDestroyInstance(instance);

    eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroySurface(display, surface);
    eglDestroyContext(display, context);
    eglTerminate(display);
    if (window) ANativeWindow_release(window);
    g_probeRunning = false;
    LOGI("probe done");
}

}  // namespace

extern "C" {

JNIEXPORT jint JNICALL JNI_OnLoad(JavaVM* vm, void*) {
    g_vm = vm;
    return JNI_VERSION_1_6;
}

// Called by ProbeActivity when its surface is created.
JNIEXPORT void JNICALL Java_com_picosender_ProbeActivity_nativeStart(
    JNIEnv* env, jobject /*this*/, jobject surface, jobject appContext) {
    if (g_running.exchange(true)) {
        LOGW("nativeStart: already running");
        return;
    }
    ANativeWindow* window = ANativeWindow_fromSurface(env, surface);
    if (!window) {
        LOGE("nativeStart: ANativeWindow_fromSurface failed");
        g_running = false;
        return;
    }
    // PICO's runtime expects the loader-init "context" to be the Activity.
    jobject ctx = env->NewGlobalRef(appContext);
    if (g_thread.joinable()) g_thread.join();
    g_thread = std::thread([window, ctx] {
        g_probeRunning = true;
        RunProbe(window, ctx);
        g_probeRunning = false;
        g_running = false;
    });
    g_thread.detach();
}

JNIEXPORT void JNICALL Java_com_picosender_ProbeActivity_nativeStop(
    JNIEnv*, jobject) {
    LOGI("nativeStop requested");
    g_running = false;
}

// ---- SenderService API (pbuffer: no Surface/Activity needed at start) ----

JNIEXPORT jboolean JNICALL Java_com_picosender_pose_OpenXrNative_start(
    JNIEnv* env, jclass, jobject context) {
    // If a previous session is still tearing down, wait for it (max ~3 s)
    // so two RunProbe threads never overlap on the same EGL/XR state.
    for (int i = 0; i < 300 && g_probeRunning.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (g_running.exchange(true)) {
        LOGW("OpenXrNative.start: already running");
        return JNI_FALSE;
    }
    jobject ctx = env->NewGlobalRef(context);
    if (g_thread.joinable()) g_thread.join();
    g_thread = std::thread([ctx] {
        g_probeRunning = true;
        RunProbe(nullptr, ctx);
        g_probeRunning = false;
        g_running = false;
    });
    g_thread.detach();
    return JNI_TRUE;
}

JNIEXPORT void JNICALL Java_com_picosender_pose_OpenXrNative_stop(
    JNIEnv*, jclass) {
    LOGI("OpenXrNative.stop requested");
    g_running = false;
}

/**
 * Copies the latest frame into `out` (54 floats, layout in SharedFrame) and
 * returns its sequence number (0 = nothing located yet). Kotlin drops frames
 * whose seq it has already seen.
 */
JNIEXPORT jint JNICALL Java_com_picosender_pose_OpenXrNative_poll(
    JNIEnv* env, jclass, jfloatArray out) {
    jsize len = env->GetArrayLength(out);
    if (len < 63) return 0;
    jfloat buf[63];
    jint seq;
    {
        std::lock_guard<std::mutex> lk(g_frameMutex);
        seq = static_cast<jint>(g_frame.seq);
        buf[0] = static_cast<jfloat>(g_frame.seq);
        buf[1] = g_frame.headValid ? 1.f : 0.f;
        std::memcpy(&buf[2], g_frame.head, sizeof(g_frame.head));
        for (int i = 0; i < 6; ++i) {
            std::memcpy(&buf[9 + i * 9], g_frame.trackers[i], 7 * sizeof(float));
            buf[9 + i * 9 + 7] = g_frame.conf[i];
            buf[9 + i * 9 + 8] = 0.f;  // status: reserved, 0 = ok
        }
    }
    env->SetFloatArrayRegion(out, 0, 63, buf);
    return seq;
}

}  // extern "C"
