using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.UI;

namespace FryBot
{
    public partial class FryBotDirector
    {
        [SerializeField] bool splitCooking = true;

        // The rice arm works at the serving tray while robot1 works at the fryer.
        // Keep both sets of recorded joint angles and advance the chicken pass.
        const float ChickenLead = 12.5f;
        const float ChickenMotionStart = 90.70f;
        const float ChickenEventStart = 90.988003f;
        const float ChickenReturnView = 103.255094f;
        const float ChickenNextStep = 108.33972f;
        const float BothArmsParked = 100f;
        const float RiceLoadStart = 81.45576f;
        const float SplitDuration = 8.8f;

        readonly List<(float time, Vector3 position, Vector3 focus)> riceViews = new();
        readonly List<(float time, Vector3 position, Vector3 focus)> chickenViews = new();
        readonly Camera[] cookingCameras = new Camera[2];
        readonly RenderTexture[] cookingTextures = new RenderTexture[2];
        Canvas cookingCanvas;
        bool cookingSplitVisible;
        bool splitViewsUnavailable;
        bool basketReturnViewActive;
        float fovBeforeBasketReturn;

        // Matched to the rim and partition of the fryer in the reference MP4.
        static readonly Vector3 BasketViewPosition = new(-.047165f, .979978f, -.012306f);
        static readonly Vector3 BasketViewForward = new(-.350336f, -.752373f, .557858f);
        static readonly Vector3 BasketViewUp = new(-.398467f, .658734f, .638195f);

        List<(float time, Dictionary<string, object> data)> BuildCookingTimeline(List<object> events)
        {
            riceViews.Clear();
            chickenViews.Clear();
            var scheduled = new List<(float time, Dictionary<string, object> data)>(events.Count);
            foreach (var value in events)
            {
                var data = MiniJson.D(value);
                float time = MiniJson.F(data["t"]);
                bool advance = splitCooking && time >= ChickenEventStart && time < ChickenNextStep;
                scheduled.Add((advance ? time - ChickenLead : time, data));
                if (!splitCooking || (string)data["type"] != "cam") continue;
                if (time >= RiceLoadStart && time < ChickenEventStart)
                    riceViews.Add((time, Vec(data["pos"]), Vec(data["look"])));
                if (time >= ChickenEventStart && time < ChickenNextStep)
                    chickenViews.Add((time, Vec(data["pos"]), Vec(data["look"])));
            }
            return scheduled.OrderBy(e => e.time).ToList();
        }

        float CookingTrackTime(string robot, float time)
        {
            if (splitCooking && robot == "robot1" && time < ChickenNextStep &&
                time + ChickenLead >= ChickenMotionStart)
                return Mathf.Min(time + ChickenLead, ChickenNextStep);
            return time;
        }

        float AdvanceCookingTime(float nextTime)
        {
            // At this point the two arms are in the same poses as the beginning of the next shot.
            return splitCooking && nextTime >= BothArmsParked && nextTime < ChickenNextStep
                ? ChickenNextStep : nextTime;
        }

        void UpdateCookingSplit(float time, bool docked)
        {
            bool show = splitCooking && !splitViewsUnavailable && docked &&
                time >= RiceLoadStart && time < RiceLoadStart + SplitDuration;
            if (cookingSplitVisible && !show)
                ShowBasketReturnView();
            SetCookingSplit(show);
        }

        void ShowBasketReturnView()
        {
            if (basketReturnViewActive) return;
            basketReturnViewActive = true;
            fovBeforeBasketReturn = cam.fieldOfView;
            cam.fieldOfView = 40.25f;
            camShot = () => (BasketViewPosition, BasketViewPosition + BasketViewForward);
            camCut = true;
            topView = false;
            var bar = (RectTransform)title.rectTransform.parent;
            bar.anchorMin = new Vector2(.039f, .806f);
            bar.anchorMax = new Vector2(.440f, .940f);
            Caption("빈 바구니 반납", "오른쪽 튀김통 위로 이동한 뒤 바구니를 내려놓아요",
                "시연 동작 · 팀 조리 동작 일부 배속 재생");
        }

        void ResetBasketReturnView()
        {
            if (!basketReturnViewActive) return;
            basketReturnViewActive = false;
            cam.fieldOfView = fovBeforeBasketReturn;
            var bar = (RectTransform)title.rectTransform.parent;
            bar.anchorMin = new Vector2(.06f, .06f);
            bar.anchorMax = new Vector2(.65f, .20f);
        }

        void SetCookingSplit(bool show)
        {
            if (show == cookingSplitVisible) return;
            if (show && cookingCanvas == null && !CreateCookingSplit()) return;
            cookingSplitVisible = show;
            cookingCanvas.gameObject.SetActive(show);
            capGroup.alpha = show ? 0f : 1f;
            foreach (var panel in cookingCameras)
                panel.enabled = show && rt == null;
        }

        bool CreateCookingSplit()
        {
            if (riceViews.Count == 0 || chickenViews.Count == 0)
            {
                splitViewsUnavailable = true;
                return false;
            }
            for (int i = 0; i < cookingTextures.Length; i++)
            {
                cookingTextures[i] = new RenderTexture(910, 602, 24, RenderTextureFormat.ARGB32)
                {
                    name = i == 0 ? "Rice loading view" : "Chicken preparation view",
                    antiAliasing = 1,
                    filterMode = FilterMode.Bilinear,
                };
                if (cookingTextures[i].Create()) continue;
                ReleaseCookingTextures();
                Debug.LogWarning("Split-screen textures could not be allocated. Continuing with the main view.");
                splitViewsUnavailable = true;
                return false;
            }
            var root = new GameObject("Cooking Split Screen", typeof(RectTransform), typeof(Canvas));
            root.transform.SetParent(transform, false);
            root.layer = LayerMask.NameToLayer("UI");
            cookingCanvas = root.GetComponent<Canvas>();
            // Game View composites this independently of the main scene camera.
            // During JPG recording the canvas must instead be included in the camera render.
            cookingCanvas.renderMode = rt == null ? RenderMode.ScreenSpaceOverlay : RenderMode.ScreenSpaceCamera;
            if (rt != null) cookingCanvas.worldCamera = cam;
            cookingCanvas.planeDistance = cam.nearClipPlane + .01f;
            cookingCanvas.sortingOrder = 10;

            var background = CreateSplitElement<Image>("Background", root.transform, Vector2.zero, Vector2.one);
            background.color = new Color32(22, 29, 31, 255);
            var layout = CreateSplitElement<RectTransform>("16:9 layout", root.transform, Vector2.zero, Vector2.one);
            var fit = layout.gameObject.AddComponent<AspectRatioFitter>();
            fit.aspectMode = AspectRatioFitter.AspectMode.FitInParent;
            fit.aspectRatio = 16f / 9f;
            var scaler = root.AddComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1920, 1080);
            scaler.screenMatchMode = CanvasScaler.ScreenMatchMode.Expand;

            AddCookingPanel(0, layout, .01667f, .490625f, "볶음밥 · FryBot Mobile 적재");
            AddCookingPanel(1, layout, .509375f, .98333f, "치킨 · 접시에 담기");
            var note = CreateSplitElement<Text>("Subtitle", layout, new Vector2(.04f, .066f), new Vector2(.96f, .164f));
            StyleSplitText(note, "FryBot Arm A/Serving Arm이 동시에 적재와 조리를 진행해요", 42, TextAnchor.MiddleCenter);
            note.color = new Color32(218, 227, 233, 255);
            return true;
        }

        void AddCookingPanel(int panel, RectTransform parent, float left, float right, string heading)
        {
            var output = cookingTextures[panel];
            var panelCamera = new GameObject(heading).AddComponent<Camera>();
            panelCamera.transform.SetParent(transform, false);
            panelCamera.clearFlags = CameraClearFlags.SolidColor;
            panelCamera.backgroundColor = cam.backgroundColor;
            panelCamera.nearClipPlane = cam.nearClipPlane;
            panelCamera.farClipPlane = cam.farClipPlane;
            panelCamera.fieldOfView = 40f;
            panelCamera.depth = cam.depth - 1f;
            panelCamera.allowHDR = false;
            panelCamera.allowMSAA = false;
            panelCamera.useOcclusionCulling = false;
            panelCamera.targetTexture = output;
            panelCamera.aspect = (float)output.width / output.height;
            panelCamera.cullingMask = cam.cullingMask & ~(1 << parent.gameObject.layer);
            panelCamera.enabled = false;
            cookingCameras[panel] = panelCamera;

            var screen = CreateSplitElement<RawImage>(heading, parent,
                new Vector2(left, .18704f), new Vector2(right, .74444f));
            screen.texture = output;
            var accent = CreateSplitElement<Image>("Accent", parent,
                new Vector2(left, .74444f), new Vector2(right, .75741f));
            accent.color = new Color32(255, 161, 40, 255);
            var label = CreateSplitElement<Text>("Heading", parent,
                new Vector2(left + .008f, .774f), new Vector2(right, .894f));
            StyleSplitText(label, heading, 52, TextAnchor.MiddleLeft);
        }

        T CreateSplitElement<T>(string name, Transform parent, Vector2 min, Vector2 max) where T : Component
        {
            var obj = new GameObject(name, typeof(RectTransform));
            obj.layer = parent.gameObject.layer;
            var rect = (RectTransform)obj.transform;
            rect.SetParent(parent, false);
            rect.anchorMin = min;
            rect.anchorMax = max;
            rect.offsetMin = rect.offsetMax = Vector2.zero;
            if (rect is T component) return component;
            var element = obj.AddComponent<T>();
            if (element is Graphic graphic) graphic.raycastTarget = false;
            return element;
        }

        static void StyleSplitText(Text text, string value, int size, TextAnchor alignment)
        {
            text.text = value;
            text.font = Resources.Load<Font>("Fonts/NanumSquareRoundB");
            text.fontSize = size;
            text.color = Color.white;
            text.alignment = alignment;
            text.resizeTextForBestFit = true;
            text.resizeTextMaxSize = size;
            text.resizeTextMinSize = 16;
        }

        (Vector3 position, Vector3 focus) CookingView(
            List<(float time, Vector3 position, Vector3 focus)> views, float time)
        {
            for (int i = views.Count - 1; i >= 0; --i)
                if (views[i].time <= time || i == 0) return (views[i].position, views[i].focus);
            return (camPos, camLook);
        }

        void RenderCookingSplit()
        {
            if (!cookingSplitVisible) return;
            AimCookingPanel(cookingCameras[0], CookingView(riceViews, cookTime));
            AimCookingPanel(cookingCameras[1], CookingView(chickenViews, cookTime + ChickenLead));
        }

        static void AimCookingPanel(Camera panel, (Vector3 position, Vector3 focus) view)
        {
            panel.transform.SetPositionAndRotation(view.position, Quaternion.LookRotation(view.focus - view.position, Vector3.up));
        }

        void CaptureCookingPanels()
        {
            if (!cookingSplitVisible) return;
            foreach (var panel in cookingCameras) panel.Render();
        }

        void ReleaseCookingTextures()
        {
            for (int i = 0; i < cookingTextures.Length; i++)
            {
                var panel = cookingCameras[i];
                if (panel != null)
                {
                    panel.enabled = false;
                    panel.targetTexture = null;
                }
                var texture = cookingTextures[i];
                if (texture == null) continue;
                cookingTextures[i] = null;
                texture.Release();
                Destroy(texture);
            }
        }

        void OnDestroy() => ReleaseCookingTextures();
    }
}
