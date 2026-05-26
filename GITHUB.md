# Objava na GitHub

Imam pripravljen repo. Sledijo dejanski koraki za objavo. Predpostavljam Windows + PowerShell, ker iz tega okolja že delaš.

## 1. Ustvari GitHub repo (preko UI)

1. Pojdi na https://github.com/new
2. **Repository name**: `panasonic-ac-nano33iot` (ali kar želiš)
3. **Description**: `Arduino Nano 33 IoT port of esphome-panasonic-ac, with MQTT/Home Assistant Discovery`
4. **Public** ali **Private** — izberi
5. **DO NOT** dodaj README, LICENSE, ali .gitignore — že imamo svoje, drugače bo merge konflikt
6. Klikni **Create repository**

GitHub ti potem prikaže "quick setup" stran z URL repo-ja, npr. `https://github.com/cupy/panasonic-ac-nano33iot.git`.

## 2. Razpakiraj zip in inicializiraj git

```powershell
# Razpakiraj kjerkoli
cd $env:USERPROFILE
Expand-Archive panasonic-ac-nano33iot.zip
cd panasonic-ac-nano33iot

# Začni git repo
git init
git branch -M main
git add .
git status   # preveri da secrets.h ni vključen (ne sme biti)
git commit -m "Initial commit: Nano 33 IoT port of esphome-panasonic-ac (WLAN + CNT)"
```

## 3. Poveži z GitHub-om in push

```powershell
git remote add origin https://github.com/<tvoj-username>/panasonic-ac-nano33iot.git
git push -u origin main
```

Prvi push te bo vprašal za login. Najlažje: brskalnik se odpre in te avtoriziraš preko GitHub CLI dialoga. Če uporabljaš token-e direktno:
- Username: tvoj GitHub username
- Password: **Personal Access Token** (ne tvoj GitHub password!) — generiraš na https://github.com/settings/tokens (Classic, scope: `repo`)

## 4. Po objavi

Edit README na GitHub-u in zamenjaj `<you>` v primeru `git clone` z dejanskim username-om.

Če želiš še:
- **Topics**: na repo strani klikni zobnik poleg "About", dodaj `arduino`, `nano-33-iot`, `panasonic`, `home-assistant`, `mqtt`, `hvac`
- **Description** v "About"
- Lahko tudi pripneš link na original DomiStyle repo

## 5. Future development workflow

```powershell
# Naredi spremembo, npr. config.h
git add PanasonicAC_Nano33IoT/config.h
git commit -m "Switch to CNT protocol"
git push
```

Če sodeluješ z drugimi:
```powershell
# Najprej povleci tuje spremembe
git pull --rebase
# Potem push
git push
```

## Optional: GitHub Actions za compile check

Če želiš da GitHub avtomatsko preveri da skicirana koda compila na vsakem push-u, ustvari `.github/workflows/build.yml`:

```yaml
name: Build sketch

on: [push, pull_request]

jobs:
  build:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: arduino/compile-sketches@v1
        with:
          fqbn: arduino:samd:nano_33_iot
          sketch-paths: |
            - PanasonicAC_Nano33IoT
          libraries: |
            - name: WiFiNINA
            - name: ArduinoMqttClient
```

To naredi build verifikacijo na vsakem commit-u, brez da moraš lokalno compile-ati.

---

**Pred prvim push-om dvakrat preveri**:
```powershell
git status
# in
git ls-files | Select-String secrets
```
Drugi ukaz mora vrniti **samo** `secrets.h.template`, nikoli `secrets.h`.
