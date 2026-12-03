using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEditor.Build.Reporting;

public static class BuildTrial
{
    public static void Linux()
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        new GameObject("ASV").AddComponent<Trial>();
        EditorSceneManager.SaveScene(scene, "Assets/Trial.unity");
        var result = BuildPipeline.BuildPlayer(new[] { "Assets/Trial.unity" },
            "Build/ASV.x86_64", BuildTarget.StandaloneLinux64, BuildOptions.None);
        if (result.summary.result != BuildResult.Succeeded)
            throw new System.Exception("Player build failed: " + result.summary.result);
    }
}
