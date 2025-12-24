import math
import sys
import copy

# Optional: Use numpy for better performance if available
try:
    import numpy as np

    USE_NUMPY = True
except ImportError:
    USE_NUMPY = False


class ParamsVRP:
    """
    Class to hold VRP parameters and read input files.
    """

    def __init__(self):
        # Default parameter initialization
        self.gap = 1e-11
        self.service_in_tw = False
        self.nbclients = 100
        self.speed = 1.0
        self.mvehic = 0
        self.capacity = 0
        self.verybig = 1e10
        self.maxlength = 0.0

        # Data structures (initialized to None first)
        self.cost = None  # 2D Matrix (for SPPRC subProblem)
        self.dist_base = None  # 2D Matrix (original distances)
        self.dist = None  # 2D Matrix (updated distances for B&B)
        self.ttime = None  # 2D Matrix
        self.edges = None  # 2D Matrix (branching weights)

        self.posx = None
        self.posy = None
        self.d = None  # demand
        self.wval = None

        self.a = None  # time window start (early)
        self.b = None  # time window end (late)
        self.s = None  # service time
        self.citieslab = None  # labels

    def init_params(self, input_path: str):
        """
        Reads VRP instance file (Solomon format) and initializes matrices.
        """
        try:
            with open(input_path, 'r') as f:
                raw_lines = f.readlines()

            # Filter out empty lines to be safe
            lines = [line.strip() for line in raw_lines if line.strip()]

            # --- Parse Header ---
            # Java code skips 4 lines and reads the 5th for Vehicle/Capacity.
            # Usually Solomon format:
            # <Name>
            # <Empty>
            # <Vehicle Section Header>
            # NUMBER     CAPACITY
            # <Values>

            # We look for the line with values.
            # Heuristic: Start from index 4 and look for the first line with digits.
            current_line_idx = 0
            found_header = False

            # Skip until we find digits for vehicles and capacity
            # Typically around line 4 or 5 in raw file
            while current_line_idx < len(lines):
                tokens = lines[current_line_idx].split()
                # Check if this line looks like "25 200" (two integers)
                if len(tokens) >= 2 and tokens[0].isdigit() and tokens[1].isdigit():
                    self.mvehic = int(tokens[0])
                    self.capacity = int(tokens[1])
                    found_header = True
                    current_line_idx += 1
                    break
                current_line_idx += 1

            if not found_header:
                raise ValueError("Could not parse Vehicle and Capacity line.")

            # --- Initialize Arrays ---
            # Size is nbclients + 2 (0 is start depot, nbclients+1 is end depot)
            size = self.nbclients + 2

            self.citieslab = [""] * size

            if USE_NUMPY:
                self.d = np.zeros(size)
                self.a = np.zeros(size, dtype=int)
                self.b = np.zeros(size, dtype=int)
                self.s = np.zeros(size, dtype=int)
                self.posx = np.zeros(size)
                self.posy = np.zeros(size)
                self.wval = np.zeros(size)

                self.dist_base = np.zeros((size, size))
                self.cost = np.zeros((size, size))
                self.dist = np.zeros((size, size))
                self.ttime = np.zeros((size, size))
                self.edges = np.zeros((size, size))
            else:
                self.d = [0.0] * size
                self.a = [0] * size
                self.b = [0] * size
                self.s = [0] * size
                self.posx = [0.0] * size
                self.posy = [0.0] * size
                self.wval = [0.0] * size

                self.dist_base = [[0.0] * size for _ in range(size)]
                self.cost = [[0.0] * size for _ in range(size)]
                self.dist = [[0.0] * size for _ in range(size)]
                self.ttime = [[0.0] * size for _ in range(size)]
                self.edges = [[0.0] * size for _ in range(size)]

            # --- Parse Client Data ---
            # Skip headers (usually 4 lines after vehicle info)
            # CUST NO.  XCOORD.   YCOORD.    DEMAND   READY TIME  DUE DATE   SERVICE TIME

            # We continue from current_line_idx. Skip lines until we find the 'Depot' (usually index 1 or 0)
            # But strictly following Java logic: it explicitly skipped 4 lines.
            lines_to_skip = 4
            while lines_to_skip > 0 and current_line_idx < len(lines):
                # Only skip if it's not data
                if lines[current_line_idx][0].isdigit():
                    # If we accidentally hit data, stop skipping
                    break
                current_line_idx += 1
                lines_to_skip -= 1

            # Read nbclients + 1 lines (Depot + Clients)
            count = 0
            while count < self.nbclients + 1 and current_line_idx < len(lines):
                line = lines[current_line_idx]
                tokens = line.split()

                # Java vs Python Split Difference:
                # Java split("\\s+") on " 1 20" -> ["", "1", "20"] (Index 1 is CUST NO)
                # Python split() on " 1 20"     -> ["1", "20"]     (Index 0 is CUST NO)
                # Adjusted indices by -1 compared to Java code.

                idx = count  # Should match tokens[0] usually

                # Careful: The loop is 0 to nbclients.
                # tokens mapping:
                # 0: CustNo, 1: X, 2: Y, 3: Demand, 4: Ready, 5: Due, 6: Service

                self.citieslab[idx] = tokens[0]
                self.posx[idx] = float(tokens[1])
                self.posy[idx] = float(tokens[2])
                self.d[idx] = float(tokens[3])
                self.a[idx] = int(tokens[4])
                self.b[idx] = int(tokens[5])
                self.s[idx] = int(tokens[6])

                if self.service_in_tw:
                    self.b[idx] -= self.s[idx]

                current_line_idx += 1
                count += 1

            # --- Setup End Depot ---
            end_node = self.nbclients + 1
            self.citieslab[end_node] = self.citieslab[0]
            self.d[end_node] = 0.0
            self.a[end_node] = self.a[0]
            self.b[end_node] = self.b[0]
            self.s[end_node] = 0
            self.posx[end_node] = self.posx[0]
            self.posy[end_node] = self.posy[0]

            # --- Calculate Distances ---
            self.maxlength = 0.0
            for i in range(size):
                max_d = 0.0
                for j in range(size):
                    # Euclidean Calculation
                    dx = self.posx[i] - self.posx[j]
                    dy = self.posy[i] - self.posy[j]
                    raw_dist = math.sqrt(dx * dx + dy * dy)

                    # Truncation logic (Solomon standard): floor(10 * x) / 10
                    truncated_dist = math.floor(10 * raw_dist) / 10.0

                    self.dist_base[i][j] = truncated_dist

                    if max_d < truncated_dist:
                        max_d = truncated_dist

                self.maxlength += max_d

            # Forbidden Arcs (M)
            for i in range(size):
                self.dist_base[i][0] = self.verybig  # Cannot enter start depot
                self.dist_base[end_node][i] = self.verybig  # Cannot leave end depot
                self.dist_base[i][i] = self.verybig  # Self loop

            # Initialize working distance matrix
            if USE_NUMPY:
                self.dist = np.copy(self.dist_base)
            else:
                self.dist = copy.deepcopy(self.dist_base)

            # --- Calculate Time ---
            for i in range(size):
                for j in range(size):
                    self.ttime[i][j] = self.dist_base[i][j] / self.speed

            # --- Initialize Costs ---
            # Only connect Source to others, and others to Sink initially
            for j in range(size):
                self.cost[0][j] = self.dist[0][j]
                self.cost[j][end_node] = self.dist[j][end_node]

        except Exception as e:
            print(f"Error reading params from {input_path}: {e}")
            import traceback
            traceback.print_exc()