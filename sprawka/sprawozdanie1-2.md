# Sprawozdanie z zadania 1 i 2

### Autorzy

  - Kamil Witoń, 275477
- Mikołaj Strużykowski, 276141

## Wyniki
### Odometria
Lokalizacja robota Pioneer 3DX na podstawie odometrii została zaimplementowana na dwa sposoby - korzystając z prędkości kół i na podstawie bezpośrednich odczytów z enkoderów.  
Obie metody korzystają z danych publikowanych przez robota na temat `/pioneer5/joint_states` typu `sensor_msgs/msg/JointState`. Wiadomość zawiera informacje o pozycjach i prędkościach kół:

- `msg.position[0]` i `msg.position[1]` - bezpośrednie odczyty enkoderów lewego i prawego koła,
- `msg.velocity[0]` i `msg.velocity[1]` - prędkości lewego i prawego koła w radianach na sekundę,
- `msg.header.stamp` - znacznik czasu potrzebny do wyznaczenia okresu próbkowania.

Położenie robota opisano za pomocą:

$$
\mathbf{p}=[X,\ Y,\ \theta]
$$

gdzie `X` i `Y` oznaczają położenie w osi poziomej i pionowej układu globalnego w milimetrach, a `theta` oznacza orientację robota w radianach.
Obie metody korzystają z macierzy obrotu `A` opisującej zależność układu odniesienia robota do globalnego układu odniesiena tworzonej na podstawie pierwszych pomiarów z `.position` i `.orientation`

$$
A = \begin{bmatrix} \cos(\theta_0) & -\sin(\theta_0) & 0 \\ \sin(\theta_0) & \cos(\theta_0) & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$
Błędy pozycji i orientacji obliczane są na podstawie wiadomości z tematu `/pioneer5/odom`, które traktowane są jako źródło prawdy. Wszystkie błędy są więc różnicą między własną implementacją odometrii, a metodą wbudowaną w robota Pioneer. 

#### Lokalizacja na podstawie prędkości kół

W tej metodzie prędkość liniowa i prędkość kątowa obliczane są na podstawie wzorów: 

$$
v=\frac{v_L+v_R}{2}
$$

$$
\omega=\frac{v_R-v_L}{D}
$$

gdzie `D = 325 mm` Kolejne przyrosty położenia wyznaczane są z różnicy czasu `dt` pomiędzy wiadomościami:

$$
\Delta\theta=\omega\,dt
$$

$$
\Delta X=v\cos(\theta+\Delta\theta)\,dt
$$

$$
\Delta Y=v\sin(\theta+\Delta\theta)\,dt
$$

Aktualne położenie otrzymuje się przez całkowanie kolejnych przyrostów.

Metoda zakłada, że prędkości kół są stałe w czasie pomiędzy kolejnymi komunikatami. Wynik tej estymacji zależy od dokładności pomiaru prędkości, okresu próbkowania oraz przyjętej odległości osi kół.  

Poniżej znajdują się mapy przedstawiające lokalizcję robota na podstawie implementowanej metody oraz danych o lokalizacji z robota, a także wykresy błędu w czasie.
Jazda w przód:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaForward.png" alt="Trajektoria jazdy w przód" style="width:49%;"><img src="./images/errorOdom/bladForward.png" alt="Błąd jazdy w przód" style="width:49%;"></div>
Jazda w tył:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaBackward.png" alt="Trajektoria jazdy w tył" style="width:49%;"><img src="./images/errorOdom/bladBackward.png" alt="Błąd jazdy w tył" style="width:49%;"></div>
Obrót w prawo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaRotRight.png" alt="Trajektoria obrotu w prawo" style="width:49%;"><img src="./images/errorOdom/bladRotRight.png" alt="Błąd obrotu w prawo" style="width:49%;"></div>
Obrów w lewo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaRotLeft.png" alt="Trajektoria obrotu w lewo" style="width:49%;"><img src="./images/errorOdom/bladRotLeft.png" alt="Błąd obrotu w lewo" style="width:49%;"></div>
Jazda po kwadracie w lewo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaSquareLeft.png" alt="Trajektoria kwadratu w lewo" style="width:49%;"><img src="./images/errorOdom/bladSquareLeft.png" alt="Błąd kwadratu w lewo" style="width:49%;"></div>
Jazda po kwadracie w prawo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaSquareRight.png" alt="Trajektoria kwadratu w prawo" style="width:49%;"><img src="./images/errorOdom/bladSquareRight.png.png" alt="Błąd kwadratu w prawo" style="width:49%;"></div>
 
#### Lokalizacja na podstawie bezpośrednich odczytów enkoderów

W tej metodzie położenie jest wyznaczane bezpośrednio z pozycji enkoderów, a nie z ich prędkości. W pliku `encoder_pos_read.py` w każdej iteracji odczytywane są pozycje enkoderów lewego i prawego koła:

$$
DL_k = msg.position[0]
$$

$$
DR_k = msg.position[1]
$$

Ponieważ liczniki enkoderów mają ograniczony zakres, wyznaczane są przyrosty `dDL` oraz `dDR` względem poprzednio zapisanych wartości:

$$
dDL=DL_k-DL_{k-1}
$$

$$
dDR=DR_k-DR_{k-1}
$$

W celu poprawnego uwzględnienia przepełnienia licznika zastosowano funkcję `compute_delta()`. Dla 16-bitowych wartości licznikowych przyrost jest obliczany modulo 65536, a następnie koregowany do przedziału `[-32768, 32767]`. Dzięki temu obrót licznika nie jest interpretowany jako duży skok w przeciwnym kierunku ruchu.

Średnie przesunięcie liniowe i obrót wyznaczono ze wzorów:

$$
ds=\frac{dDL+dDR}{2\cdot128}
$$

$$
d\theta=\frac{dDR-dDL}{128D}
$$

W obu przypadkach współczynnik `128` wynika z przeliczenia przyrostu enkoderów na przesunięcie w milimetrach implementowanej przez ten program.

Aby uwzględnić zmianę orientacji w trakcie kroku, przesunięcia w układzie globalnym obliczono jako:

$$
\Delta X=ds\cos\left(\theta+\frac{d\theta}{2}\right)
$$

$$
\Delta Y=ds\sin\left(\theta+\frac{d\theta}{2}\right)
$$

Następnie nowa orientacja została obliczona jako:

$$
\theta_k=\theta_{k-1}+d\theta
$$

W tej metodzie położenie jest sumą przyrostów wyliczonych z liczby impulsów enkoderów. Dzięki temu nie jest wymagane całkowanie prędkości w czasie.

Poniżej przedstawiono trajektorię wyznaczoną na podstawie bezpośrednich odczytów enkoderów oraz wykresy błędu względem wbudowanej odometrii robota.

Jazda w przód:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaOdomEncoder/trajektoriaForward.png" alt="Trajektoria jazdy w przód z enkoderów" style="width:49%;"><img src="./images/errorOdomEncoder/bladForward.png" alt="Błąd jazdy w przód z enkoderów" style="width:49%;"></div>

Jazda w tył:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaOdomEncoder/trajektoriaBackward.png" alt="Trajektoria jazdy w tył z enkoderów" style="width:49%;"><img src="./images/errorOdomEncoder/bladBackward.png" alt="Błąd jazdy w tył z enkoderów" style="width:49%;"></div>

Obrót w prawo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaOdomEncoder/trajektoriaRot_right.png" alt="Trajektoria obrotu w prawo z enkoderów" style="width:49%;"><img src="./images/errorOdomEncoder/bladRot_right.png" alt="Błąd obrotu w prawo z enkoderów" style="width:49%;"></div>

Obrót w lewo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaOdomEncoder/trajektoriaRot_left.png" alt="Trajektoria obrotu w lewo z enkoderów" style="width:49%;"><img src="./images/errorOdomEncoder/bladRot_left.png" alt="Błąd obrotu w lewo z enkoderów" style="width:49%;"></div>

Jazda po kwadracie w lewo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaOdomEncoder/trajektoriaSquare_left.png" alt="Trajektoria kwadratu w lewo z enkoderów" style="width:49%;"><img src="./images/errorOdomEncoder/bladSquare_left.png" alt="Błąd kwadratu w lewo z enkoderów" style="width:49%;"></div>

Jazda po kwadracie w prawo:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaOdomEncoder/trajektoriaSquare_right.png" alt="Trajektoria kwadratu w prawo z enkoderów" style="width:49%;"><img src="./images/errorOdomEncoder/bladSquare_right.png" alt="Błąd kwadratu w prawo z enkoderów" style="width:49%;"></div>

#### Porównanie własnych implementacji z odometrią robota

Temat `/pioneer5/odom` nie jest używany jako źródło żadnej z własnych estymacji. Służy wyłącznie jako niezależny wynik porównawczy, generowany przez wbudowany system odometrii robota.

Dane z `/odom` zawierają pozycję w metrach oraz orientację w postaci kwaternionu. Po przeliczeniu pozycji na milimetry i zamianie kwaternionu na kąt Yaw obie trajektorie są sprowadzane do tego samego punktu początkowego:

$$
X_{odom,rel}=X_{odom}-X_{odom,start}
$$

$$
Y_{odom,rel}=Y_{odom}-Y_{odom,start}
$$

$$
\theta_{odom,rel}=\theta_{odom}-\theta_{odom,start}
$$

Błędy estymacji obliczane są jako różnica własnego wyniku i odometrii wbudowanej:

$$
e_X=X-X_{odom}
$$

$$
e_Y=Y-Y_{odom}
$$

$$
e_\theta=\mathrm{atan2}\left(\sin(\theta-\theta_{odom}),
\cos(\theta-\theta_{odom})\right)
$$

Kąt błędu jest normalizowany do przedziału `[-pi, pi]`. Historia położenia oraz błędy w czasie są zapisywane i prezentowane na wykresach utworzonych po zakończeniu działania węzła.

Obie implementacje cechują kumulacyjny charakter błędu. Każdy nieprawidłowy przyrost prędkości lub pozycji enkodera wpływa na wszystkie kolejne pozycje. Główne źródła błędu to poślizg kół, nieidealna kalibracja odległości osi możliwe nierówności podłoża(zakładamy, że robot jeździ po płaskiej powierzchni XY). Metoda oparta na prędkościach dodatkowo zależy od dokładności i okresu publikacji danych prędkości, natomiast metoda oparta bezpośrednio na odczytach enkoderów jest bardziej podatna na błędy przy całkowaniu przyrostów licznika.
### Lokalizacja na podstawie znaczników

Lokalizacja na podstawie znaczników Decawave została wykonana z wykorzystaniem czterech kotwic radiowych. Węzeł subskrybuje temat `/pioneer2/tag_status`, z którego pobiera współrzędne `x`, `y`, `z` kotwic oraz odległości pomiędzy tagiem i każdą kotwicą. Położenie referencyjne jest pobierane z tematu `/pioneer2/tag_pose` i służy wyłącznie do porównania wyniku estymacji.

Położenie estymowane jest jako punkt `p = [X, Y, Z]`, dla którego teoretyczna odległość od każdej kotwicy wynosi:

$$
d_i=\sqrt{(X-X_i)^2+(Y-Y_i)^2+(Z-Z_i)^2}
$$

Metoda minimalizuje różnicę pomiędzy odległościami wyliczonymi z estymowanej pozycji a odległościami zmierzonymi przez system Decawave:

$$
r_i(p)=d_i-d_i^{pomiar}
$$

Dla czterech kotwic położenie jest wyznaczane metodą najmniejszych kwadratów za pomocą funkcji `least_squares`:

$$
\hat p=\arg\min_p\sum_{i=1}^{4}\left(r_i(p)\right)^2
$$

W implementacji początkowy punkt optymalizacji ustawiono na `[4, 3, -1]`, natomiast metodą optymalizacji jest `trf`. Nie wykorzystywano natomiast pola `dist_qf`, więc każda kotwica ma równy udział w estymacji, niezależnie od jakości jej pomiaru.
Jeżeli w danej paczce program otrzymuje informacje o odległości z 3 lub mnie kotwic, ignoruje tą wiadomość, stąd mogą brać się szpilki w wykresach błędu, gdy pozycja nie jest aktualizowana w oczekiwaniu na pełne informacje.

Błąd pozycji względem danych referencyjnych obliczono oddzielnie dla każdej osi:

$$
e_X=X-X_{ref}
$$

$$
e_Y=Y-Y_{ref}
$$

$$
e_Z=Z-Z_{ref}
$$

Poniżej przedstawiono trajektorie oraz wykresy błędu dla trzech pomiarów.

Pomiar 1:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaDecawave/mapaDecawave1.png" alt="Mapa lokalizacji Decawave pomiar 1" style="width:49%;"><img src="./images/errorDecawave/bladDecawave1.png" alt="Błąd lokalizacji Decawave pomiar 1" style="width:49%;"></div>

Pomiar 2:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaDecawave/mapaDecawave2.png" alt="Mapa lokalizacji Decawave pomiar 2" style="width:49%;"><img src="./images/errorDecawave/bladDecawave2.png" alt="Błąd lokalizacji Decawave pomiar 2" style="width:49%;"></div>

Pomiar 3:
<div style="display:flex; gap:1%;"><img src="./images/trajektoriaDecawave/mapaDecawave3.png" alt="Mapa lokalizacji Decawave pomiar 3" style="width:49%;"><img src="./images/errorDecawave/bladDecawave3.png" alt="Błąd lokalizacji Decawave pomiar 3" style="width:49%;"></div>


## Wnioski

Lokalizacja odometryczna kumuluje przyrosty położenia i orientacji, dlatego wraz z ruchem błąd przyrostowy może znacznie się zwiększać. Największa niepewność dotyczy długich ruchów i obrotów, a jego źródłem jest m.in. poślizg kół, niedokładna odległość kół od siebie.

Metoda na podstawie kotwic może początkowo wykazywać duży błąd pozycji, ponieważ estymowana pozycja jest wyznaczana z pomiarów odległości i jest silnie zależna od błędów pomiarowych oraz geometrii kotwic. Po ustabilizowaniu pomiarów jej przyrostowy charakter jest znacznie słabszy niż odometrii, a kolejne położenia nie są obliczane przez całkowanie poprzednich błędów.

Zastosowanie rozszerzonego filtra Kalmana mogłoby równocześnie korygować dryf odometrii bezwzględnymi pomiarami na podstawie znaczników i poprawić dokładność oraz stabilność wyznaczanej pozycji w czasie.