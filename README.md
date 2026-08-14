# Drone Sentinel — détecteur RF passif pour Flipper Zero

Application Flipper Zero qui surveille en continu deux bandes radio et déclenche une alarme sonore/vibrante/visuelle quand une activité RF inhabituelle est détectée :

1. **Sub-GHz (300–928 MHz)** via le CC1101 **interne** du Flipper. Pertinent pour les liaisons RC/FPV analogiques 433/868/915/923 MHz, ExpressLRS, TBS Crossfire, jouets radiocommandés.
2. **2,4 GHz (2400–2483 MHz)** via un module **nRF24L01+** externe câblé sur le port GPIO. Le nRF24 ne décode pas de protocole — il détecte la **présence de porteuse** (RPD) canal par canal, avec une attention particulière aux 3 canaux d'annonce Bluetooth LE (37/38/39, soit 2402/2426/2480 MHz) où les drones conformes à la réglementation **Remote ID** diffusent leur identification.

## Ce que l'appli fait — et ne fait PAS

- ✅ Détection passive uniquement (réception seule, aucune émission, aucun brouillage).
- ✅ Alarme configurable : buzzer, vibreur, LED, journal des 8 dernières détections.
- ⚠️ **Ce n'est pas un décodeur Remote ID.** Le Flipper (même avec le nRF24) ne peut pas décoder le contenu des trames Bluetooth LE — il détecte seulement qu'« il se passe quelque chose » sur les canaux d'annonce BLE (37/38/39), ce qui peut aussi être un téléphone, une oreillette, un tracker, etc. C'est un indice, pas une identification certaine.
- ⚠️ Ne détecte pas les drones qui utilisent uniquement le Wi-Fi 5,8 GHz ou l'OcuSync/Lightbridge propriétaire (hors bande du CC1101 et du nRF24).
- ⚠️ Le scan Sub-GHz est un simple seuil de RSSI sur une liste fixe de fréquences ISM — il ne distingue pas un drone d'un autre appareil radio sur la même bande.

## Câblage nRF24L01+

Bus SPI externe du Flipper (« SPI D ») :

| nRF24L01+ | Flipper (broche GPIO) |
|---|---|
| CE | 6 (PB2) |
| CSN | 4 (PA4) |
| SCK | 5 (PB3) |
| MOSI | 2 (PA7) |
| MISO | 3 (PA6) |
| VCC | 9 (3V3) |
| GND | 8, 11 ou 18 (GND) |
| IRQ | non connecté |

**CC1101 externe : non utilisé pour l'instant.** Une première version tentait de basculer automatiquement sur un module CC1101 externe branché sur le connecteur dédié, mais cela provoquait des gels/crashs du Flipper (probablement un souci de câblage/connexion SPI sur ce module précis). L'appli utilise donc uniquement le CC1101 interne (`sentinel_subghz_start()` dans [drone_sentinel.c](drone_sentinel.c)). Pour ré-activer le module externe plus tard, il faudra vérifier son câblage sur le connecteur dédié et retester `subghz_devices_get_by_name("cc1101_ext")` isolément.

## Compilation et installation

Le projet a été compilé et testé sur un Flipper Zero sous firmware **RogueMaster (API 88)**. `ufbt` télécharge par défaut le SDK du firmware officiel — pour matcher l'API 88, on utilise le canal `dev` (donne API 88.2, suffisamment proche pour RogueMaster qui en dérive) :

```bash
pip install ufbt
cd drone_sentinel
ufbt update --channel dev
ufbt build
ufbt launch
```

`ufbt update --channel dev` n'est à faire qu'une fois (ou après une mise à jour de firmware). Si votre Flipper est sous firmware officiel (release), inutile de changer de canal — le défaut suffit.

`ufbt launch` compile puis installe directement sur un Flipper connecté en USB (qFlipper doit être fermé). Sinon, copiez `dist/drone_sentinel.fap` (ou `build/drone_sentinel.fap` après compilation) vers `/ext/apps/Tools/` sur le Flipper via qFlipper ou le gestionnaire de fichiers.

## Utilisation

1. Lancer l'appli (Apps → Tools → Drone Sentinel).
2. Menu de démarrage : régler les seuils d'alarme (RSSI Sub-GHz, % d'activité 2,4 GHz) et activer/désactiver chaque module, le son et le vibreur.
3. **START** pour lancer la surveillance.
4. Écran principal : barres de niveau Sub-GHz et 2,4 GHz en temps réel. Bouton **OK** bascule vers le journal des détections. **Retour** arrête le scan et revient au menu.

## Pistes d'évolution (non implémentées)

- Décodage réel des trames Remote ID (ASTM F3411) en mode promiscuous sur le nRF24 : nécessite un dé-blanchissement (whitening) manuel + vérification CRC24 + parsing du payload BLE en logiciel temps réel. Technique connue (façon sniffers BLE à base de nRF24) mais complexe à fiabiliser sans matériel de test physique.
- Liste de fréquences Sub-GHz éditable depuis le menu plutôt que codée en dur.
- Détection Wi-Fi/2,4 GHz via un module ESP32 (ex. carte WiFi Devboard) pour couvrir le Remote ID diffusé en Wi-Fi NAN/beacon, hors de portée du nRF24 seul.

## Avertissement légal

Réception passive uniquement — aucune émission, aucun brouillage. Vérifiez la réglementation locale avant toute utilisation, notamment concernant l'interception de communications.
