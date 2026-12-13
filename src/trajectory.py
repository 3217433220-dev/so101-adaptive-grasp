def blend(x):
    """五次时间缩放，端点速度、加速度均为零。"""
    return x**3*(10+x*(-15+6*x))


def segment(a,b,ticks,mode):
    for k in range(1,ticks+1):
        yield b if mode=='step' else a+(b-a)*blend(k/ticks)
