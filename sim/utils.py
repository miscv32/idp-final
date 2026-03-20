import random
import sys
import time
from config import NOISE_AMPLITUDE, RANDOM_SEED


if RANDOM_SEED is None:
    RANDOM_SEED = random.randrange(sys.maxsize)
    print("Seed:", RANDOM_SEED)

random.seed(RANDOM_SEED)


def noise() -> float:
    """Returns a random number in the range (-NOISE_AMPLITUDE, NOISE_AMPLITUDE)"""
    return random.gauss(0, NOISE_AMPLITUDE)


global master_log
master_log = ""

start_time = time.time()


def log(*args, flush=False) -> None:
    """Write logs to buffer for printing/file output.
    flush = True: print to stdout immediately
    flush = False: don't print to stdout immediately
    Print statements are slow enough to affect the controller behaviour nondeterministically (!!)"""
    global master_log
    if flush:
        print(*args)

    master_log += f"[{time.time() - start_time}s] "
    master_log += " ".join([str(x) for x in args]) + "\n"
