// 프로젝트를 처음 열면 시연 장면(Assets/Scenes/FryBotDemo.unity)을 만들고 엶. 메뉴: FryBot/...
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

[InitializeOnLoad]
public static class FryBotSetup
{
    const string ScenePath = "Assets/Scenes/FryBotDemo.unity";

    static FryBotSetup()
    {
        EditorApplication.delayCall += () =>
        {
            if (!File.Exists(ScenePath)) MakeScene();
            else if (SceneManager.GetActiveScene().path != ScenePath && !Application.isBatchMode) EditorSceneManager.OpenScene(ScenePath);
        };
    }

    [MenuItem("FryBot/시연 장면 다시 만들기")]
    public static void MakeScene()
    {
        PlayerSettings.colorSpace = ColorSpace.Linear;
        PlayerSettings.defaultScreenWidth = 1920;
        PlayerSettings.defaultScreenHeight = 1080;
        PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
        PlayerSettings.resizableWindow = true;
        PlayerSettings.runInBackground = true;
        PlayerSettings.productName = "FryBotDemo";
        IncludeShader("Standard");          // 실행 파일에서 Shader.Find("Standard") 가 되도록
        Directory.CreateDirectory("Assets/Scenes");
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var cam = new GameObject("Main Camera") { tag = "MainCamera" }.AddComponent<Camera>();
        cam.transform.position = new Vector3(0, 1, -2);
        new GameObject("FryBot Demo").AddComponent<FryBot.FryBotDirector>();
        EditorSceneManager.SaveScene(scene, ScenePath);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
        Debug.Log("FryBot 시연 장면을 만들었어요: " + ScenePath + "  ▶ Play 를 누르면 시연이 시작돼요");
    }

    static void IncludeShader(string name)
    {
        var sh = Shader.Find(name);
        var gs = AssetDatabase.LoadAssetAtPath<UnityEngine.Rendering.GraphicsSettings>("ProjectSettings/GraphicsSettings.asset");
        if (sh == null || gs == null) return;
        var so = new SerializedObject(gs);
        var arr = so.FindProperty("m_AlwaysIncludedShaders");
        for (int i = 0; i < arr.arraySize; i++) if (arr.GetArrayElementAtIndex(i).objectReferenceValue == sh) return;
        arr.InsertArrayElementAtIndex(arr.arraySize);
        arr.GetArrayElementAtIndex(arr.arraySize - 1).objectReferenceValue = sh;
        so.ApplyModifiedProperties();
    }

    [MenuItem("FryBot/리눅스 실행 파일 빌드")]
    public static void Build()
    {
        if (!File.Exists(ScenePath)) MakeScene();
        var r = BuildPipeline.BuildPlayer(new[] { ScenePath }, "Build/FryBotDemo.x86_64", BuildTarget.StandaloneLinux64, BuildOptions.None);
        Debug.Log("빌드 결과: " + r.summary.result + " " + r.summary.totalSize / 1e6 + "MB");
        if (Application.isBatchMode) EditorApplication.Exit(r.summary.result == UnityEditor.Build.Reporting.BuildResult.Succeeded ? 0 : 1);
    }
}
