"""Native VS Code task controller (Windows). No custom extension required."""
import json, os, re, subprocess, sys, shutil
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
    try:
        from serial.tools.list_ports import comports
    except ImportError:
        value=input("COM port (see Windows Device Manager): ").strip().upper()
        if not re.fullmatch(r"COM\d+",value): raise ValueError("Expected COM port, e.g. COM6")
        state["port"]=value; save(); return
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
def candidates():
    roots=[state.get('idf'),os.environ.get('IDF_PATH')]
    for base in [Path('C:/Espressif/frameworks'),Path.home()/'esp',Path.home()/'.espressif/frameworks',Path('C:/esp')]:
        roots.extend(str(x) for x in sorted(base.glob('esp-idf*'),reverse=True))
    return list(dict.fromkeys(str(Path(x)) for x in roots if x and (Path(x)/'export.bat').is_file()))
def config():
    if not (ROOT/'sdkconfig').exists():
        import shutil
        shutil.copyfile(ROOT/'sdkconfig.verified',ROOT/'sdkconfig')
def invoke(folder,*args):
    folder=Path(folder).resolve()
    export=folder/'export.bat'
    script=folder/'tools'/'idf.py'
    if not export.is_file() or not script.is_file():
        raise RuntimeError('Incomplete ESP-IDF installation: '+str(folder))
    import tempfile
    # Literal absolute paths: no dependency on CMD variable expansion.
    command='python "'+str(script)+'" '+subprocess.list2cmdline(list(args))
    print('ESP-IDF launcher v3:',script,flush=True)
    with tempfile.TemporaryDirectory() as tmp:
        bat=Path(tmp)/'run_idf.cmd'
        bat.write_text('@echo off\ncall "'+str(export)+'"\nif errorlevel 1 exit /b %errorlevel%\ncd /d "'+str(ROOT)+'"\nif errorlevel 1 exit /b %errorlevel%\n'+command+'\nexit /b %errorlevel%\n')
        subprocess.run([os.environ.get('COMSPEC','cmd.exe'),'/d','/c',str(bat)],cwd=ROOT,check=True)
def install_idf():
    if input('Download ESP-IDF v5.5.6 and ESP32-S3 tools from Espressif/GitHub? [y/N] ').strip().lower() != 'y':
        return None
    git = shutil.which('git')
    if not git:
        if input('Git is required. Install Git using winget? [y/N] ').strip().lower() != 'y': return None
        winget = shutil.which('winget')
        if not winget: raise RuntimeError('winget unavailable. Install Git from https://git-scm.com/download/win and retry.')
        subprocess.run([winget,'install','--id','Git.Git','--exact','--source','winget','--accept-package-agreements','--accept-source-agreements'],check=True)
        git = shutil.which('git') or next((str(x) for x in [Path(os.environ.get('ProgramFiles','C:/Program Files'))/'Git/cmd/git.exe',Path(os.environ.get('LOCALAPPDATA',''))/'Programs/Git/cmd/git.exe'] if x.is_file()),None)
        if not git: raise RuntimeError('Restart VS Code after installing Git and retry setup.')
    folder = Path.home()/'esp'/'esp-idf-v5.5.6'
    folder.parent.mkdir(parents=True,exist_ok=True)
    if not folder.exists():
        subprocess.run([git,'clone','--branch','v5.5.6','--depth','1','--recursive','--shallow-submodules','https://github.com/espressif/esp-idf.git',str(folder)],check=True)
    else:
        tag=subprocess.check_output([git,'-C',str(folder),'describe','--tags','--exact-match'],text=True).strip()
        if tag!='v5.5.6': raise RuntimeError('Existing installation is not v5.5.6; choose another folder or move it manually.')
        subprocess.run([git,'-C',str(folder),'submodule','update','--init','--recursive'],check=True)
    env=os.environ.copy(); env['PATH']=str(Path(git).parent)+os.pathsep+str(Path(sys.executable).parent)+os.pathsep+env.get('PATH','')
    subprocess.run([os.environ.get('COMSPEC','cmd.exe'),'/d','/c','install.bat','esp32s3'],cwd=folder,env=env,check=True)
    return str(folder)
def setup():
    options=candidates()
    choice=choose('ESP-IDF setup (required version: 5.5.6)',options+['Install / repair ESP-IDF 5.5.6 automatically','Enter installation folder','Open official ESP-IDF installer'])
    if choice=='Install / repair ESP-IDF 5.5.6 automatically': choice=install_idf()
    if choice=='Open official ESP-IDF installer':
        import webbrowser
        webbrowser.open('https://dl.espressif.com/dl/esp-idf/')
        print('Install ESP-IDF 5.5.6 with ESP32-S3 tools, then run Setup again.')
        return
    if choice=='Enter installation folder': choice=input('ESP-IDF folder: ').strip().strip('"')
    if not choice: return
    if not (Path(choice)/'export.bat').is_file(): raise RuntimeError('export.bat not found in selected folder')
    invoke(choice,'--version')
    state['idf']=choice; save(); config()
    print('ESP-IDF environment verified and saved. Confirm version 5.5.6 above.')
def idf(*args):
    options=candidates()
    folder=options[0] if options else None
    if not folder:
        setup(); folder=state.get('idf')
    if not folder or not (Path(folder)/'export.bat').is_file(): raise RuntimeError('Install ESP-IDF and run option 1 first.')
    config(); invoke(folder,*args)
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
    menu = [('Setup / repair ESP-IDF environment', 'setup'), ('Select visual model', 'model'), ('Select audio model', 'audio'), ('Select detection mode', 'detection'), ('Configure YOLO thresholds', 'settings'), ('Select COM port', 'port'), ('Build', 'build'), ('Build and flash', 'flash'), ('Serial monitor', 'monitor'), ('Monitor SD capture', 'capture'), ('SD picture location', 'pictures')]
    labels = [label for label, _ in menu]
    while True:
        print(f'\nModel: {model()} | Port: {state.get("port","not selected")}')
        print('Audio:',selection('ACTIVE_AUDIO_MODEL',AUDIO_MODELS),'| Mode:',selection('ACTIVE_DETECTION_MODE',DETECTION_MODES))
        selected=choose('Pedestrian control panel',labels)
        if not selected: return
        try: run(dict(menu)[selected])
        except (RuntimeError,ValueError,subprocess.CalledProcessError,OSError) as e: print('Error:',e)
if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: print('\nStopped.')
    except (RuntimeError,ValueError,subprocess.CalledProcessError,OSError) as e: print('Error:',e); sys.exit(1)
