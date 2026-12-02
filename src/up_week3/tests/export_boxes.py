import xml.etree.ElementTree as ET
from pathlib import Path
import sys
root_dir=Path(__file__).resolve().parents[1]
out_dir=Path(sys.argv[1]) if len(sys.argv)>1 else Path('work')
out_dir.mkdir(parents=True, exist_ok=True)
for maze in ('a','b'):
 root=ET.parse(root_dir / 'worlds' / f'maze_{maze}.sdf').getroot()
 boxes=[];target=None
 for link in root.findall('.//model/link'):
  xyz=[float(v) for v in link.findtext('pose','0 0 0 0 0 0').split()]
  size=link.findtext('collision/geometry/box/size')
  if size:
   sx,sy,sz=map(float,size.split())
   if xyz[2]-sz/2 < -1 < xyz[2]+sz/2:
    boxes.append((xyz[0],xyz[1],sx/2,sy/2))
  if link.attrib['name']=='red_target':target=xyz[:2]
 (out_dir / f'maze_{maze}.boxes').write_text(' '.join(map(str,target))+'\n'+'\n'.join(' '.join(map(str,b)) for b in boxes))
