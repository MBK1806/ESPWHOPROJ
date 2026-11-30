"""Native VS Code task controller (Windows). No custom extension required."""
import json, os, re, subprocess, sys
from pathlib import Path
from contextlib import contextmanager
ROOT=Path(__file__).resolve().parent
STATE=ROOT/'.pedestrian-local.json'
HEADER=ROOT/'main/model_selection.hpp'
DETECTION_HEADER=ROOT/'main/detection_selection.hpp'
AUDIO_MODELS={'K-means':'AUDIO_KMEANS','SVM':'AUDIO_SVM','Both':'AUDIO_BOTH'}
DETECTION_MODES={'Visual only':'MODE_VISUAL','Audio only':'MODE_AUDIO','Both':'MODE_BOTH'}
MODELS={'PICO':'MODEL_PICO','YOLOv8n':'MODEL_YOLOV8','YOLOv9t':'MODEL_YOLOV9','YOLO11n':'MODEL_YOLO11'}
state=json.loads(STATE.read_text()) if STATE.exists() else {}
def save(): STATE.write_text(json.dumps(state,indent=2))
def choose(title, items):
    print('\n'+title)
    for i,item in enumerate(items,1): print(f'  {i}. {item}')
    while True:
        s=input('Select number (Enter to cancel): ').strip()
        if not s: return None
        if s.isdigit() and 1<=int(s)<=len(items): return items[int(s)-1]
def model():
    token=re.search(r'^#define ACTIVE_MODEL (\w+)',HEADER.read_text(),re.M)[1]
    return next(k for k,v in MODELS.items() if v==token)
def select_model():
    m=choose('Detection model',list(MODELS))
    if m: HEADER.write_text(re.sub(r'^#define ACTIVE_MODEL \w+', '#define ACTIVE_MODEL '+MODELS[m],HEADER.read_text(),flags=re.M)); print('Selected',m,'— build and flash to apply.')
def selection(name, options):
    token=re.search(r'^#define '+name+r' (\w+)',DETECTION_HEADER.read_text(),re.M)[1]
    return next(k for k,v in options.items() if v==token)
def select_setting(title,name,options):
    value=choose(title,list(options))
    if value:
        DETECTION_HEADER.write_text(re.sub(r'^#define '+name+r' \w+', '#define '+name+' '+options[value],DETECTION_HEADER.read_text(),flags=re.M))
        print('Selected',value,'— build and flash to apply.')
def select_audio(): select_setting('Audio model','ACTIVE_AUDIO_MODEL',AUDIO_MODELS)
def select_detection(): select_setting('Detection mode','ACTIVE_DETECTION_MODE',DETECTION_MODES)
def dependencies():
    try: import serial; import PIL
    except ImportError:
        if input('Install pyserial and Pillow? [y/N] ').lower()!='y': raise RuntimeError('Receiver dependencies missing')
        subprocess.run([sys.executable,'-m','pip','install','pyserial','Pillow'],check=True)
def port():
    dependencies()
    from serial.tools.list_ports import comports
    ports=list(comports()); labels=[f'{x.device} — {x.description}' for x in ports]
    choice=choose('Serial port',labels+['Enter port manually'])
    if choice=='Enter port manually': value=input('COM port: ').strip().upper()
    elif choice: value=ports[labels.index(choice)].device
    else: return
    if not re.fullmatch(r'COM\d+',value,re.I): raise ValueError('Expected COM port, e.g. COM6')
    state['port']=value; save()
def get_port():
    if not state.get('port'): port()
    if not state.get('port'): raise RuntimeError('No port selected')
    return state['port']
def setup():
    dependencies()
    candidates=[Path(os.environ['IDF_PATH'])] if os.environ.get('IDF_PATH') else []
    candidates+=sorted(Path('C:/Espressif/frameworks').glob('esp-idf-v*'),reverse=True)
    candidates=[str(x) for x in candidates if (x/'export.bat').exists()]
    choice=choose('ESP-IDF installation',list(dict.fromkeys(candidates))+['Enter installation folder'])
    if choice=='Enter installation folder': choice=input('ESP-IDF folder: ').strip().strip('"')
    if choice:
        if not (Path(choice)/'export.bat').is_file(): raise RuntimeError('export.bat not found')
        state['idf']=choice; save()
    if not (ROOT/'sdkconfig').exists():
        import shutil
        shutil.copyfile(ROOT/'sdkconfig.verified',ROOT/'sdkconfig')
    print('Setup saved. ESP-IDF 5.5.6 is the tested version.')
def idf(*args):
    if not state.get('idf') and not os.environ.get('IDF_PATH'): setup()
    if not (ROOT/'sdkconfig').exists():
        import shutil
        shutil.copyfile(ROOT/'sdkconfig.verified',ROOT/'sdkconfig')
    if state.get('idf'):
        export=Path(state['idf'])/'export.bat'
        if not export.exists(): raise RuntimeError('ESP-IDF setup path invalid; run Setup again')
        # All arguments are fixed tokens or validated COM ports.
        command=f'call "{export}" && idf.py '+subprocess.list2cmdline(list(args))
        subprocess.run(command,shell=True,cwd=ROOT,check=True)
    else: subprocess.run(['idf.py',*args],cwd=ROOT,check=True)
@contextmanager
def lock():
    # OS releases lock when process exits, even after task termination.
    import msvcrt
    with (ROOT/'.pedestrian.lock').open('a+b') as f:
        f.seek(0,2)
        if f.tell()==0: f.write(b'0'); f.flush()
        f.seek(0)
        try: msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
        except OSError: raise RuntimeError('Another controller task is active. Stop it first.')
        try: yield
        finally: f.seek(0); msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)
def build(): idf('build')
def flash():
    p=get_port(); idf('-p',p,'build','flash'); state['flashed']={'port':p,'model':model(),'audio':selection('ACTIVE_AUDIO_MODEL',AUDIO_MODELS),'mode':selection('ACTIVE_DETECTION_MODE',DETECTION_MODES)}; save()
def capture():
    print('Capture is automatic on the microSD card. Opening serial monitor.')
    monitor()
def monitor(): idf('-p',get_port(),'monitor')
def pictures():
    print('Pictures are on the microSD card in captures/. Power off the ESP32 before removing the card.')
def settings():
    f=ROOT/'main/yolo_detect.hpp'; s=f.read_text()
    for name,label in [('m_score_thr','YOLO confidence'),('m_nms_thr','YOLO NMS IoU')]:
        match=re.search(r'('+name+r'\s*=\s*)([\d.]+)f',s)
        val=input(f'{label} percent [{float(match[2])*100:g}]: ').strip()
        if val:
            n=float(val)
            if not 0<n<=100: raise ValueError('Use a percentage above 0 and at most 100')
            s=re.sub(r'('+name+r'\s*=\s*)[\d.]+f',lambda m:m[1]+f'{n/100:.4f}f',s)
    f.write_text(s); print('Saved YOLO settings. Build and flash to apply. PICO unchanged.')
ACTIONS={'model':select_model,'port':port,'build':build,'flash':flash,'capture':capture,'monitor':monitor,'pictures':pictures,'settings':settings,'setup':setup,'audio':select_audio,'detection':select_detection}
def run(action):
    with lock(): ACTIONS[action]()
def main():
    action=sys.argv[1] if len(sys.argv)>1 else 'menu'
    if action!='menu': run(action); return
    labels=['Select model','Select port','Build','Build and flash','Monitor SD capture','Serial monitor','SD picture location','YOLO thresholds','Setup / verify','Select audio model','Select detection mode']
    while True:
        print(f'\nModel: {model()} | Port: {state.get("port","not selected")}')
        print('Audio:',selection('ACTIVE_AUDIO_MODEL',AUDIO_MODELS),'| Mode:',selection('ACTIVE_DETECTION_MODE',DETECTION_MODES))
        selected=choose('Pedestrian control panel',labels)
        if not selected: return
        try: run(list(ACTIONS)[labels.index(selected)])
        except (RuntimeError,ValueError,subprocess.CalledProcessError,OSError) as e: print('Error:',e)
if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: print('\nStopped.')
    except (RuntimeError,ValueError,subprocess.CalledProcessError,OSError) as e: print('Error:',e); sys.exit(1)
