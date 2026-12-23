import re
import sys
from collections import defaultdict
import logging

DEPENDENCY_RE = re.compile(
    r"DEPENDENCY: Agent (\d+) depends on agent (\d+)"
)

TIMESTEP_RE = re.compile(
    r"TIMESTEP (\d+)"
)

def adjacent(pos_a, pos_b):
    ax, ay = pos_a
    bx, by = pos_b
    return abs(ax - bx) + abs(ay - by) == 1


def parse_log(path):
    """
    Parse PIBT log file and extract dependency edges per timestep.
    """
    timestep = None
    chains = defaultdict(list)

    with open(path, "r") as f:
        for line in f:
            # detect timestep
            ts_match = TIMESTEP_RE.search(line)
            if ts_match:
                timestep = int(ts_match.group(1))
                continue

            # detect dependency edges
            dep_match = DEPENDENCY_RE.search(line)
            if dep_match and timestep is not None:
                a = int(dep_match.group(1))
                b = int(dep_match.group(2))
                chains[timestep].append((a, b))

    return chains




def build_graph(chains, logger):
    for ts, edges in chains.items():
        list_of_edges = [[]]
        for a, b in edges:
            found=0
            if a != b:
                for z in list_of_edges:
                    if len(z) > 0:
                        if a == z[len(z)-1]:
                            found+=1
                        if b == z[0]:
                            found+=2
            if found==0:
                list_of_edges.append([a,b])
            else:
                if found == 1:
                    for z in list_of_edges:
                        if len(z) > 0:
                            if a == z[len(z)-1]:
                                z.append(b)
                elif found == 2:
                    for z in list_of_edges:
                        if len(z) > 0:
                            if b == z[0]:
                                z.insert(0,a)
                elif found == 3:
                    start=None
                    end=None
                    for z in list_of_edges:
                        if len(z) >0:
                            if a == z[len(z)-1]:
                                start=z
                                list_of_edges.remove(z)
                            if b == z[0]:
                                end=z
                                list_of_edges.remove(z)
                    if start is not None and end is not None:
                        start.extend(end)
                        list_of_edges.append(start)

        logger.info("Dependency chains found in log at timestep %d:", ts)
        for chain in list_of_edges:
            if len(chain) > 1:
                logger.info(" -> ".join(map(str, chain)))

def main():
    logger = logging.getLogger("dependencies")
    logger.setLevel(logging.INFO)
    handler=logging.FileHandler("dependencies.log")
    formatter = logging.Formatter("%(asctime)s %(levelname)s %(message)s")
    handler.setFormatter(formatter)
    logger.addHandler(handler)
    chains = parse_log("C:\\Users\\linav\\OneDrive - Nexus365\\Documents\\prague_research\\pypibt\\pibt.log")

    if not chains:
        logger.info("No dependency chains found in log.")

    #simplified code
    """
    for ts, edges in chains.items():
        logger.info("Dependency chains found in log at timestep %d:", ts)
        for chain in chains[ts]:
            if len(chain) > 1:
                logger.info(" -> ".join(map(str, chain)))
    """
    dot = build_graph(chains,logger)

if __name__ == "__main__":
    main()

