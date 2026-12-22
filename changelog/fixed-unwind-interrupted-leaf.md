Stack unwinding now continues past a leaf function that an interrupt or a fault stopped. Before, the backtrace ended there and left out its callers.
