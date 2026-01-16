import csv
import os
import open3d as o3d

INPUT_CSV = "/home/wiss/juja/storage/group/srl/slamAndMapping/Autoassess/elios3-tum/E300L122060007_01581_388_1flight/lidar0/data.csv"
OUTPUT_DIR = "/home/wiss/juja/storage/group/srl/slamAndMapping/Autoassess/elios3-tum/E300L122060007_01581_388_1flight/lidar0/pcd"
POINTS_PER_PCD = 32768
SOME_INITIAL_DATA = 20

os.makedirs(OUTPUT_DIR, exist_ok=True)


def write_pcd(filename, points):
    """
    points: list of tuples (x, y, z, intensity, ring)
    """
    with open(filename, "w") as f:
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        f.write("FIELDS x y z intensity ring\n")
        f.write("SIZE 4 4 4 4 4\n")
        f.write("TYPE F F F F U\n")
        f.write("COUNT 1 1 1 1 1\n")
        f.write(f"WIDTH {len(points)}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {len(points)}\n")
        f.write("DATA ascii\n")

        for x, y, z, intensity, ring in points:
            f.write(f"{x} {y} {z} {intensity} {ring}\n")


def csv_to_pcd():
    batch = []
    batch_start_timestamp = None
    cnt_save = 0
    with open(INPUT_CSV, newline="") as csvfile:
        reader = csv.reader(csvfile)

        # Skip commented header line
        header = next(reader)
        if header[0].startswith("#"):
            header[0] = header[0].lstrip("#")

        for row in reader:
            timestamp_ns = int(float(row[0]))

            if batch_start_timestamp is None:
                batch_start_timestamp = timestamp_ns
                print(timestamp_ns)

            point = (
                float(row[1]),  # x
                float(row[2]),  # y
                float(row[3]),  # z
                float(row[4]),  # intensity
                int(float(row[5]))  # ring (CSV stores as float)
            )

            batch.append(point)

            if len(batch) == POINTS_PER_PCD:
                cnt_save += 1
                pcd_filename = os.path.join(
                    OUTPUT_DIR, f"{batch_start_timestamp}.pcd"
                )

                write_pcd(pcd_filename, batch)
                print(f"Written: {pcd_filename}")
                pcd = o3d.io.read_point_cloud(pcd_filename)
                o3d.visualization.draw_geometries([pcd])

                batch = []
                batch_start_timestamp = None
                if  cnt_save > SOME_INITIAL_DATA:
                    break

    print("Conversion complete.")


if __name__ == "__main__":
    csv_to_pcd()
