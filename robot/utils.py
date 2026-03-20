global master_log
master_log = ""


def log(*args, flush=False) -> None:
    """Write logs to buffer for printing/file output.
    flush = True: print to stdout immediately (!!)
    flush = False: don't print to stdout immediately (you probably want this!)
    Print statements are slow enough to affect the controller behaviour nondeterministically (!!)"""
    global master_log
    if flush:
        print(*args)
    master_log += " ".join([str(x) for x in args]) + "\n"


def flatten_2(xss):
    return [x for xs in xss for x in xs]
