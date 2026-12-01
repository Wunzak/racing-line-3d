//! # Wizualizacja 3D i Optymalizacja Trajektorii Wyścigowej (`racing_line_3d`)
//!
//! Biblioteka główna projektu służącego do generowania trójwymiarowej geometrii zakrętów toru wyścigowego,
//! symulacji dynamiki pojazdu w oparciu o model punktowy z kołem tarcia (*Friction Circle*) oraz
//! numerycznej optymalizacji linii przejazdu (*racing line*) minimalizującej całkowity czas odcinka.
//!
//! ## Architektura modułów
//! - [`track`] – parametryczna generacja przekrojów zakrętu 3D (presety: *Parabolica*, *Szykana S*, *Nawrót*),
//!   obsługa pochylenia poprzecznego (*banking*), zmian wysokości oraz budowanie siatek trójkątnych (`CpuMesh`).
//! - [`physics`] – obliczenia krzywizny 3D metodą Mengera, limitów przyczepności bocznej z uwzględnieniem bankingu
//!   oraz dwukierunkowy algorytm wyznaczania profilu prędkości (*Forward-Backward Pass*).
//! - [`optimizer`] – wyznaczanie i porównywanie trzech trajektorii (środkowej, geometrycznej minimalnej krzywizny
//!   oraz czasowo-optymalnej z efektem *Late Apex*) oraz generowanie kolorowanych wstęg 3D.
//! - [`ui`] – interaktywny panel sterowania `egui` z suwakami na żywo, opisem modelu fizycznego oraz wykresami
//!   telemetrycznymi `egui_plot` (profil prędkości `v(s)` i diagram przeciążeń `G-G`).

/// Moduł optymalizacji trajektorii przejazdu oraz generowania wstęg 3D dla poszczególnych linii.
pub mod optimizer;
/// Moduł modelu fizycznego pojazdu, koła tarcia i obliczania profilu prędkości.
pub mod physics;
/// Moduł geometrii zakrętu 3D, przekrojów poprzecznych oraz siatek nawierzchni i krawężników.
pub mod track;
/// Moduł interfejsu graficznego `egui` oraz wykresów telemetrycznych `egui_plot`.
pub mod ui;
