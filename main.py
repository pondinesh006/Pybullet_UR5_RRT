import os
import cv2
import time
import numpy as np
import pybullet as p
from datetime import datetime
from ur5_robot import UR5ROBOT
from planner import APFRRTPlanner
from utils import setup_simulation, create_sphere, append_to_csv, summarize, generate_plot

# ============================================================
# MAIN
# ============================================================
def main():
    """
    Main entry point for the RRT planning experiment.
    """
    # =====================================================
    # 1️⃣ CONNECT IN DIRECT MODE (FAST PLANNING)
    # =====================================================
    p.connect(p.DIRECT)
    table_id = setup_simulation()

    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    results_dir = os.path.join("results", timestamp)
    os.makedirs(results_dir, exist_ok=True)

    start_q = np.array([0, -2.3, 2.3, 0, 1.5, 0])
    goal_q  = np.array([0, -0.7, 0.7, 0, 1.5, 0])

    robot = UR5ROBOT(start_q, p)
    robot.load_robot()

    obstacles = [
        create_sphere(0.12,[0.4,0.0,0.75]),
        create_sphere(0.12,[0.5,0.35,0.75]),
        create_sphere(0.12,[0.5,-0.35,0.75]),
        create_sphere(0.12,[0.7,0.05,0.75]),
        create_sphere(0.12,[0.8,-0.35,0.75]),
        create_sphere(0.12,[0.8,0.35,0.75])
    ]

    # =====================================================
    # 2️⃣ BASELINE RRT
    # =====================================================
    baseline_csv = os.path.join(results_dir, "baseline_results.csv")
    baseline_planner = APFRRTPlanner(robot, obstacles, table_id, p, use_apf=False)

    baseline_results = []
    best_baseline_path = None
    best_baseline_length = float("inf")

    for trial in range(20):

        success, t, length, nodes, path = \
            baseline_planner.plan(start_q, goal_q)

        baseline_results.append((success, t, length, nodes))

        append_to_csv(
            baseline_csv,
            [trial+1, success, t, length, nodes]
        )

        if success and length < best_baseline_length:
            best_baseline_length = length
            best_baseline_path = path

    # =====================================================
    # 3️⃣ APF-RRT
    # =====================================================
    apf_csv = os.path.join(results_dir, "apf_results.csv")
    apf_planner = APFRRTPlanner(robot, obstacles, table_id, p, use_apf=True)

    apf_results = []
    best_apf_path = None
    best_apf_length = float("inf")

    for trial in range(20):

        success, t, length, nodes, path = \
            apf_planner.plan(start_q, goal_q)

        apf_results.append((success, t, length, nodes))

        append_to_csv(
            apf_csv,
            [trial+1, success, t, length, nodes]
        )

        if success and length < best_apf_length:
            best_apf_length = length
            best_apf_path = path

    # =====================================================
    # 4️⃣ SUMMARY
    # =====================================================
    baseline_summary = summarize(baseline_results)
    apf_summary = summarize(apf_results)

    summary_file = os.path.join(results_dir, "summary.txt")

    with open(summary_file, "w") as f:

        f.write("=== FINAL COMPARISON ===\n\n")

        f.write(f"Baseline Success: {baseline_summary['success_rate']} / 20\n")
        f.write(f"Baseline Avg Time: {baseline_summary['avg_time']:.3f}\n")
        f.write(f"Baseline Avg Length: {baseline_summary['avg_length']:.3f}\n")
        f.write(f"Baseline Avg Nodes: {baseline_summary['avg_nodes']:.1f}\n\n")

        f.write(f"APF Success: {apf_summary['success_rate']} / 20\n")
        f.write(f"APF Avg Time: {apf_summary['avg_time']:.3f}\n")
        f.write(f"APF Avg Length: {apf_summary['avg_length']:.3f}\n")
        f.write(f"APF Avg Nodes: {apf_summary['avg_nodes']:.1f}\n")

    print("\nExperiment completed successfully.")
    print("Results saved in:", results_dir)

    # =====================================================
    # 5️⃣ GUI EXECUTION
    # =====================================================
    p.disconnect()
    p.connect(p.GUI)

    table_id = setup_simulation()
    p.setGravity(0,0,0)

    robot = UR5ROBOT(start_q, p)
    robot.load_robot()

    obstacles = [
        create_sphere(0.12,[0.4,0.0,0.75]),
        create_sphere(0.12,[0.5,0.35,0.75]),
        create_sphere(0.12,[0.5,-0.35,0.75]),
        create_sphere(0.12,[0.7,0.05,0.75]),
        create_sphere(0.12,[0.8,-0.35,0.75]),
        create_sphere(0.12,[0.8,0.35,0.75])
    ]

    if best_apf_path is None:
        return

    gui_planner = APFRRTPlanner(robot, obstacles, table_id, p, use_apf=True)

    smoothed_path = gui_planner.smooth_path(best_apf_path, iterations=200)
    smoothed_length = gui_planner.compute_path_length(smoothed_path)

    with open(summary_file, "a") as f:
        f.write("\n--- Smoothing ---\n")
        f.write(f"Original Length: {best_apf_length:.3f}\n")
        f.write(f"Smoothed Length: {smoothed_length:.3f}\n")
        f.write(f"Nodes Before: {len(best_apf_path)}\n")
        f.write(f"Nodes After: {len(smoothed_path)}\n")

    # Save comparison plot
    generate_plot(
        baseline_summary,
        apf_summary,
        os.path.join(results_dir, "comparison.png")
    )

    print("Visualization complete.")

    width = 1024
    height = 768

    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    video_path = os.path.join(results_dir, "apf_motion.mp4")
    video = cv2.VideoWriter(video_path, fourcc, 30, (width, height))

    for q in smoothed_path:
        robot.move_arm(q)
        p.stepSimulation()

        img = p.getCameraImage(width, height)
        rgb = img[2]

        frame = np.array(rgb, dtype=np.uint8).reshape((height, width, 4))
        frame = frame[:, :, :3]
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        video.write(frame)
        time.sleep(0.03)

    video.release()

    for _ in range(500):
        p.stepSimulation()
        time.sleep(0.01)

    p.disconnect()

# ============================================================

if __name__ == "__main__":
    main()
