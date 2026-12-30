"""Gaps from the claws to the body and to each other, by arm angle and claw opening: ../.venv/bin/python pinch-gaps-locked.py"""
import importlib.util
import sys

import numpy as np

sp=importlib.util.spec_from_file_location("cl","check-locked.py");C=importlib.util.module_from_spec(sp);sp.loader.exec_module(C)
import gaps
def g(armL,armR,cl,cr):
    q=C.HOME.copy(); q[0:2]=-26; q[8:12]=[armL,armR,cl,cr]; z=gaps.least(q,30)
    f=lambda a,b: round(min([v for k,v in z.items() if a in k and b in k]+[99]),1)
    return f('body','left finger'),f('body','right finger'),f('left finger','right finger')
print('gap body-left finger, body-right finger, finger-finger; both claws open alike')
for arm in(-72,-90,-115,-130,-140,-145,-150,-155,-160,-165,-170,-175,-180):
    print(arm,{o:g(arm,arm,-o,-o) for o in(0,5,10,14,18,24,48)},flush=True)
