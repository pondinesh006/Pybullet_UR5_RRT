import csv
import numpy as np
import pybullet as p
import pybullet_data
import matplotlib.pyplot as plt

# ============================================================
# SIMULATION SETUP
# ============================================================
def setup_simulation():
    """
    Sets up the simulation environment.
    """
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0,0,-9.81)

    p.loadURDF("plane.urdf")
    table_id = p.loadURDF("table/table.urdf",[0.5,0,0],useFixedBase=True)
    return table_id

# ============================================================
# OBSTACLE CREATION
# ============================================================
def create_sphere(radius, position, color=[1,0,0,1]):
    """
    Creates a sphere obstacle.
    """
    col = p.createCollisionShape(p.GEOM_SPHERE, radius=radius)
    vis = p.createVisualShape(p.GEOM_SPHERE, radius=radius, rgbaColor=color)

    body = p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=col,
        baseVisualShapeIndex=vis,
        basePosition=position
    )
    return body

def append_to_csv(filename, row):
    """
    Appends a row to a CSV file.
    """
    header = ["Trial",
              "Success",
              "Planning_Time",
              "Path_Length",
              "Node_Count"]

    try:
        with open(filename, "x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(header)
    except FileExistsError:
        pass

    with open(filename, "a", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(row)

# =====================================================
# 4️⃣ SUMMARIZE RESULTS
# =====================================================
def summarize(results):
    """
    Summarizes the results of the planner.
    """
    successes = [r[0] for r in results]
    times = [r[1] for r in results if r[0]]
    lengths = [r[2] for r in results if r[0]]
    nodes = [r[3] for r in results if r[0]]

    return {
        "success_rate": sum(successes),
        "avg_time": np.mean(times) if times else 0,
        "avg_length": np.mean(lengths) if lengths else 0,
        "avg_nodes": np.mean(nodes) if nodes else 0
    }

def generate_plot(baseline, apf, save_path):
    """
    Generates a bar plot comparing the results of the baseline and APF-RRT planners.
    """
    labels = ['Time', 'Length', 'Nodes']
    baseline_vals = [
        baseline['avg_time'],
        baseline['avg_length'],
        baseline['avg_nodes']
    ]
    apf_vals = [
        apf['avg_time'],
        apf['avg_length'],
        apf['avg_nodes']
    ]

    x = np.arange(len(labels))
    width = 0.35

    plt.bar(x - width/2, baseline_vals, width, label='Baseline')
    plt.bar(x + width/2, apf_vals, width, label='APF-RRT')

    plt.xticks(x, labels)
    plt.legend()
    plt.title("Planner Comparison")

    plt.savefig(save_path)
    plt.close()
