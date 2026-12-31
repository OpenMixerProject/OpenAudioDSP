# SPDX-License-Identifier: GPL-3.0-only
"""Check the DSP2 rack contract and size its two pools from C++ allocation sites."""
import re
import sys
from pathlib import Path


def check(ok, reason):
    if not ok:
        sys.exit(f"DSP2 effect pool: {reason}; review the rack and pool layout")


def compact(path):
    code = re.sub(r'//[^\n]*|/\*.*?\*/', '', path.read_text(), flags=re.S)
    return re.sub(r'\s+', '', code)


effects = Path(sys.argv[1])
audio = compact(effects / 'audio.cpp')
check('boolaudioCheckFxPresence(intnewFxId,intfxId){if(newFxId==fxId){'
      'for(inti=0;i<8;i++){if((fxSlots[i]!=NULL)&&(fxSlots[i]->getType()==fxId))'
      '{returntrue;}}}returnfalse;}' in audio and
      'getType(){returnFX_DEFEEDBACK;}' in compact(effects / 'fxDeFeedback.h'),
      'cannot prove that DeFeedback is unique')
change, switch, _ = audio.partition('voidaudioFxChangeSlot(')[2].partition('switch(newFxId)')
check(switch and 'if(fxSlots[fxSlot]!=NULL){deletefxSlots[fxSlot];fxSlots[fxSlot]=0;}'
      'if(audioCheckFxPresence(newFxId,FX_REVERB)){return;};'
      'if(audioCheckFxPresence(newFxId,FX_UPMIXER)){return;};'
      'if(audioCheckFxPresence(newFxId,FX_DEFEEDBACK)){return;};' in change
      and 'newfx' not in change and '#if' not in change.partition('#if')[2],
      'expected delete, singleton check, then new')

for source in map(Path, sys.argv[3:]):
    check(not re.search(r'(?:malloc|calloc|realloc|free)\(', compact(source)),
          f'unexpected allocator use in {source}')

# sharc-cxx expresses new in 32-bit words. Match its result to the constructor,
# not the order of the switch cases. Reject unfamiliar users of the allocator.
ir = Path(sys.argv[2]).read_text()
check(re.search(r'^@fxSlots = .*global \[8 x ptr\]', ir, re.M), 'expected eight slots')
rack = re.search(r'^define [^\n]*@audioFxChangeSlot\(.*?\n}', ir, re.M | re.S)
check(rack, 'missing audioFxChangeSlot definition')
rack = rack[0]
sites = re.findall(r'(%\w+) = [^\n]*@malloc\(i32 (?:noundef )?(\d+)\)', rack)
users = re.findall(r'^(?!declare )[^\n]*@(?:malloc|calloc|realloc|_Zn[aw]\w*)\b', ir, re.M)
check(len(users) == len(sites) and sites, 'unexpected allocation outside the rack or dynamic size')
sizes = {}
for result, words in sites:
    ctor = re.search(r'@_ZN\d+(fx\w+?)C[12]E\w*\(ptr [^,\n]*dereferenceable\((\d+)\) '
                     + result + ',', rack)
    check(ctor and ctor[1] not in sizes, f'unrecognized or duplicate allocation {result}')
    # The i386 carrier counts octets, whereas malloc receives SHARC words.
    check(int(ctor[2]) == 4 * int(words), f'{ctor[1]} allocation disagrees with class size')
    sizes[ctor[1]] = int(words)

large = sizes.pop('fxDeFeedback', 0)
check(sizes and 328 < large <= 3678 and large % 2 == 0, f'DeFeedback needs {large} words')
for name, words in sizes.items():
    check(0 < words <= 328, f'{name} needs {words} words, only DeFeedback may exceed 328')
print('#define SMALL_WORDS', (max(sizes.values()) + 1) & ~1)
print('#define LARGE_WORDS', large)
