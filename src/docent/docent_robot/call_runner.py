import time
from docent_robot.tour_runner import run_tour, default_ask_text


def call_tour(
    call_queue,
    home,
    nav,
    make_pose,
    task_result,
    *,
    dwell_sec=5.0,
    max_retries=1,
    feedback_period=2.0,
    status=print,
    cancelled=lambda: False,
    spin=lambda timeout: time.sleep(timeout),
    on_arrive=None,
    now=time.monotonic,
    is_free=lambda x, y: True,
    say=None,
    clear_wait_sec=10.0,
    near_dist=1.5,
    max_nearby=6,
    ask_text=default_ask_text,
    spot_ok=None,
    keep_running=lambda: True,
):
    at_home = True
    def go_to(stop,greet = True):
 
        run_tour(
                nav,
                [stop],
                make_pose,
                task_result,
                dwell_sec=dwell_sec if greet else 0,
                max_retries=max_retries,
                feedback_period=feedback_period,
                status=status,
                cancelled=cancelled,
                spin=spin,
                on_arrive=on_arrive if greet else None,
                now=now,
                is_free=is_free,
                say=say,
                clear_wait_sec=clear_wait_sec,
                near_dist=near_dist,
                max_nearby=max_nearby,
                ask_text=ask_text,
                spot_ok=spot_ok,
            )
    
    while keep_running():
        stop = call_queue.next()
        
        
        if stop is None:
            if not at_home:
                go_to(home,greet=False)
                at_home =True
            spin(0.1)
            continue
        go_to(stop)
        at_home = False
        call_queue.done()
        
    
