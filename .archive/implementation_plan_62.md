# Implementation Plan

## Task summary

Source: GitHub issue #62
Base branch: develop
Evidence: screenshot,cli,text; target: pr

Extend `docs/modules/ROOT/pages/geodesic.adoc` so that it explains the algorithms of `com.irurueta.navigation.geodesic`:
equations (MathJax) checked against the code, one SVG figure per concept, cited sources and one code example per algorithm.
`averaging.adoc` is the model to follow. **Read the issue before each task** (`gh issue view 62`): R1 to R11 and AC1 to
AC-DOC are defined there.

Choices made without asking:

- **One page, not several.** AC1 names `geodesic.adoc`, `averaging.adoc` already has 929 lines, and R11 wants the examples
  next to the algorithms.
- **The page follows the code where it differs from the 2013 paper.** The differences are listed in "Current code state",
  and each one is cited to the addenda of the paper or to GeographicLib. Do not copy those equations from the paper.
- **`whats-new.adoc` is not edited.** It has no section for unreleased versions and only release commits write its entries. One line
  goes under `[Unreleased]` in `CHANGELOG.md`, so that the next release picks it up.
- **Checks are run with scratch programs outside the repository.** The issue forbids changes to main and test sources.
- **The full series coefficients are not all printed.** `A1`, `C1`, `C1'`, `A2`, `C2` are given in full (short). For `A3`,
  `C3` and `C4`, the page gives their form and leading terms, and cites where the complete ones are.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1. `geodesic.adoc` contains `[stem]` blocks for R1 to R8, and every symbol is defined where it first appears." | manual: read the built page section by section | Task 4, Task 5, Task 6, Task 7, Task 10 | screenshot |
| 2 | "AC2. The figures of R9 exist as SVG files under `docs/modules/ROOT/images/geodesic/` and are included with `image::` and an alternative text." | `xmllint`, `grep` of the `image::` macros | Task 1, Task 4, Task 5, Task 6, Task 10 | screenshot |
| 3 | "AC3. Every equation matches the implementation (names of coefficients, order of the series, units), verified by reading `Geodesic`, `GeodesicLine`, `PolygonArea`, `Gnomonic` and `GeoMath`." | scratch program transcribing the equations of the page, compared with the API | Task 8 | text |
| 4 | "AC4. Every algorithm section links to its entry in `reference.adoc`, and the new entries of R10 are there." | `grep` of `xref:reference.adoc#bib-`; HTTP check of the new links | Task 2, Task 10 | text |
| 5 | "AC5. The code examples compile against the current API and their stated results are correct." | scratch program with every example of the page | Task 9 | cli |
| 6 | "AC6. The Antora site builds without warnings or errors, the equations render with MathJax and the figures are legible in the built HTML." | Antora build with `--log-failure-level=warn`; look at the built page | Task 10 | screenshot |
| 7 | "AC-DOC. This issue is documentation only: no change to the main or test sources. `whats-new.adoc` is updated if the documentation changes are listed there." | `git diff --stat develop -- src` is empty; `/iru-update-docs` | Task 3, Task 11 | none |

## Current code state

- **Docs site**: `docs/` (Antora 3.2.2). `stem` is `latexmath`, rendered on the server by `@djencks/asciidoctor-mathjax`
  (packages `ams` and `boldsymbol` only) to inline SVG. `docs/node_modules` is installed. The site builds today without
  warnings: `cd docs && npx antora antora-playbook.yml --to-dir <scratch dir> --log-failure-level=warn`.
- **Page**: `geodesic.adoc` (366 lines) has API usage only, with inline symbols and no `[stem]` block. Its sections are:
  Getting a distance, Azimuths and destination, Paths and polygons, Units and invalid inputs, What a geodesic is
  (`#results`, Choosing the outputs), Stepping along a geodesic, Polygon perimeter and area (`#polygon-area`), Gnomonic
  projection, Numerical building blocks, References. Keep every one, and both anchors.
- **Style of the model** (`averaging.adoc`): equations as `[stem]` + `++++` blocks; inline `stem:[...]`, where a `]` inside
  is escaped as `\]`; `image::averaging/x.svg["alt text",width=520]`; citations as
  `xref:reference.adoc#bib-karney2013[Karney, 2013]`; lines of at most 120 columns; short, plain sentences.
  In tables, escape a `|` inside `stem:[...]` or use `\lvert`/`\rvert`.
- **Style of the figures** (`docs/modules/ROOT/images/averaging/*.svg`): hand-written SVG, `viewBox` about 480x330, white
  background `rect`, `font-family="Helvetica, Arial, sans-serif"`, text of 10.5 to 12 px, colors `#2b6cb0` (blue),
  `#c05621` (orange), `#2f855a` (green), `#718096`/`#a0aec0`/`#4a5568` (grays), `#1a202c` (black), XML comments, numeric
  entities for Greek letters and subscripts, no scripts and no external resources.
- **Code**, in `src/main/java/com/irurueta/navigation/geodesic`:
  - `Geodesic`: constructor (`f1`, `e2`, `ep2`, `n`, `b`, `c2`), `GEODESIC_ORDER = 6`, `a1m1f`, `c1f`, `c1pf`, `a2m1f`,
    `c2f`, `a3coeff`/`a3f`, `c3coeff`/`c3f`, `c4coeff`/`c4f`, `sinCosSeries` (Clenshaw), `inverseInt`, `lengths`,
    `astroid`, `inverseStart`, `lambda12`, `computePolygon`.
  - `GeodesicLine`: `lineInit` and `genPosition`. `Gnomonic`: `forward`, `reverse`. `PolygonArea`: `addPoint`, `addEdge`,
    `compute`, `transit`. `Accumulator.add`. `GeoMath`: `norm`, `polyval` (Horner), `sum`, `angDiff`, `sincosd`.

### Where the code differs from Karney (2013)

The addenda are https://geographiclib.sourceforge.io/geod-addenda.html, already linked from `bib-karney2013`.

| Topic | Paper | Code (what the page must say) | Source |
|---|---|---|---|
| `A2` | eq. (42), factor (1-ε) | factor 1/(1+ε), see Task 4 | addenda |
| `C4` | eq. (63), powers of e'² and k² | powers of `n` and `ε`, 6 coefficients `C40` to `C45` | addenda |
| Direct problem | reverted series only | one more Newton step on `I1` when \|f\| > 0.01 | addenda |
| Newton iteration | plain | bracket plus bisection, see Task 5 | addenda |
| Starting guess | ω₁₂ = λ₁₂/w̄ (eq. 48) | ω₁₂ = λ₁₂/((1-f) w_m) for short lines, ω₁₂ = λ₁₂ otherwise | GeographicLib |
| Astroid scale | Δ = f a π cos²β₁ (eq. 53) | also multiplied by `A3` | GeographicLib |
| Astroid result | α₁ from eq. (56) | ω₁₂ is estimated from μ, then α₁ from eq. (49) | GeographicLib |

### Checked values (WGS84), to be used in the text and the examples

- Table 2 of the paper: φ₁ = 40°, α₁ = 30°, s₁₂ = 10 000 km gives φ₂ = 41.79331020506°, λ₁₂ = 137.84490004377°,
  α₂ = 149.09016931807°; `getEquatorialAzimuth()` 22.55394020262°, `getEquatorialArc()` 43.99915364500°. Table 7: S₁₂ =
  84 275 623.42235 km² (the API gives 84 275 623.42).
- Table 6: φ₁ = -30°, φ₂ = 29.9°, λ₁₂ = 179.8° gives α₁ = 161.89052473633°, α₂ = 18.09073724574°, s₁₂ = 19 989 832.827610 m.
- Barcelona (41.3851, 2.1734) to Paris (48.8566, 2.3522): s₁₂ = 830 457.255 m, α₁ = 0.907832°, α₂ = 1.034799°, a₁₂ =
  7.472630°, m₁₂ = 828 112.825 m, M₁₂ = 0.991533140, M₂₁ = 0.991538073, S₁₂ = 89 747.82 km².
- From Barcelona, azimuth 45°, 500 km: φ₂ = 44.484328°, λ₂ = 6.617680°, α₂ = 48.029213°.
- Gnomonic, center Barcelona, point Paris: x = 13 232.652 m, y = 835 079.377 m, rk = 0.991533140; `reverse` returns Paris.
  On the equator, M₁₂ = 0 (the horizon) at λ₁₂ = 90°(1-f) = 89.698247°; `forward(0, 0, 0, 95)` gives `NaN`, rk = -0.092711.
- Triangle (41.3851, 2.1734), (41.3947, 2.1900), (41.4036, 2.1744): perimeter 5443.6082 m, area 1 381 623.3769 m², equal to
  minus the sum of the three `S12`. Square around the pole at latitude 80°: area 2.507270e12 m².
- Equator: from (0, 0) to (0, 179), azimuth 90°, 19 926 188.852 m; from (0, 0) to (0, 180), azimuth 0° (over the pole),
  20 003 931.459 m. The equator is the shortest path only up to λ₁₂ = 180°(1-f) = 179.396494°.
- Haversine with R = (2a + b)/3 = 6 371 008.771 m: Barcelona to Paris 830 911.798 m (454.5 m, 0.055% too long). In 2 000 000
  random pairs the relative error was between -0.446% and +0.561%. The extremes are short lines: north-south at the equator
  (+0.5614%) and near the poles (-0.4467%).
- Vincenty's inverse: Barcelona to Paris converges in 4 iterations to 830 457.255 m. From (-30, 0) to (29.9, 179.8) its
  first iteration gives λ = 180.25°, over 180°, which is the failure Vincenty describes. `Geodesic` solves the same case.

### Checked citations

- Karney (2013): eqs. (1)-(4) ellipsoid, (5) Clairaut, (6) β, (7)-(9) s, λ and k, (10)-(14) triangle NEP, (15)-(18) I1,
  (20)-(21) C1', (23)-(25) I3, (27)-(30) differential equation, Wronskian and derivatives, (31)-(33) addition rules, (37)
  curvature, (38)-(43) m₁₂, M₁₂, J and I2, (44)-(47) inverse problem, (48)-(51) starting guess, (52)-(57) astroid, (58)-(62)
  and (64) area, (65)-(68) gnomonic. Sections: 2 direct, 3 differential, 4 inverse, 5 starting point, 6 area, 7
  implementation, 8 gnomonic. Figures 1 to 7. Tables 2 to 7 are worked examples.
- Karney (2011): section 9 errors, section 15 areas of a polygon.
- Vincenty (1975): direct (1)-(9), longitude (10)-(11), inverse (13)-(21); the text after (21) states the failure for nearly
  antipodal points, when λ from (11) exceeds π.
- Snyder (1987), page 30, eq. (5-3a): haversine form, attributed there to Sinnott (1984).
- Bessel (1825), section 5 (expansion of the distance integral) and section 11; Helmert (1880), eqs. (5.5.1), (5.6.8),
  (5.8.14), (6.5.1) and (7.3.7), as cited by Karney (2013).

## Implementation steps

No task touches `src`. For the prose, follow `averaging.adoc`: say what each equation is for, in short sentences.

### Group 1 — Parallelizable: yes

- [x] Task 1. **Draw the figures** in `docs/modules/ROOT/images/geodesic/`, in the style described above. Compute the
  coordinates of curves and points instead of guessing them. Render each one to PNG (headless Chrome) and look at it: no
  overlapping or clipped text, legible at the width used in the page.
  - [x] Task 1.1. `direct-inverse-problems.svg`: ellipsoid with the pole N, the equator, points 1 and 2, their meridians, the
    geodesic with its length s₁₂, the azimuths α₁ and α₂ (forward, clockwise from north), φ₁, φ₂ and λ₁₂. A caption line for
    each problem: what is given and what is found (Karney 2013, fig. 1).
  - [x] Task 1.2. `auxiliary-sphere.svg`: triangle NEP on the sphere, with E the northward crossing of the equator, α₀ at E, α at
    P, and sides and angles labelled with both names: β (φ), σ (s), ω (λ) (Karney 2013, fig. 2).
  - [x] Task 1.3. `reduced-latitude.svg`: meridian ellipse, with exaggerated flattening, inside the circle of radius a. A point P
    of the ellipse, its projection parallel to the axis onto the circle, the angle β from the center to that projection, and φ
    between the normal at P and the equatorial plane. The normal must be truly perpendicular to the ellipse and must not
    pass through the center.
  - [x] Task 1.4. `reduced-length-and-scale.svg`: two panels. (a) two geodesics leaving point 1 at an angle dα₁, separated m₁₂ dα₁ at
    point 2. (b) two geodesics parallel at point 1, separated dt₁, and separated M₁₂ dt₁ at point 2 (Karney 2013, fig. 3).
  - [x] Task 1.5. `area-under-geodesic.svg`: two panels. (a) the quadrilateral between a geodesic and the equator, shaded, with S₁₂. (b)
    a polygon whose area is the signed sum of the ones of its edges, with eastward edges positive and westward negative.
  - [x] Task 1.6. `gnomonic-projection.svg`: plane tangent at the center C, a point P, its projection at distance ρ and azimuth α₁, axes
    x (east) and y (north), and the horizon where M₁₂ = 0.
  - [x] Task 1.7. `antipodal-astroid.svg`: the astroid x = -sin³α₁, y = -cos³α₁ around the antipodal point O, with some of the lines
    x/sin α₁ + y/cos α₁ + 1 = 0 tangent to it and the point 2 at (x, y) (Karney 2013, fig. 6).
  - Done: 7 SVG files in `docs/modules/ROOT/images/geodesic/`; `xmllint` passes; each one rendered with headless Chrome
    at 520 px and 1040 px and checked visually. Documentation only: no tests, coverage or code-quality gates apply.
- [x] Task 2. **Add the new entries to `docs/modules/ROOT/pages/reference.adoc`**, after `bib-geographiclib`, in the format of the others, each
  ending with what it is used for in xref:geodesic.adoc[]. The links were checked: they resolve.
  - [x] Task 2.1. `bib-bessel1825`: "The calculation of longitude and latitude from geodesic measurements", _Astronomische Nachrichten_,
    vol. 331, no. 8, pp. 852-861, 2010 (translation by C. F. F. Karney and R. E. Deakin of the 1825 paper, vol. 4, no. 86, pp.
    241-254), doi:10.1002/asna.201011352, arXiv:0908.1824.
  - [x] Task 2.2. `bib-helmert1880`: _Die mathematischen und physikalischen Theorieen der höheren Geodäsie_, vol. 1, Teubner, 1880; English
    translation, Aeronautical Chart and Information Center, 1964, https://doi.org/10.5281/zenodo.32050.
  - [x] Task 2.3. `bib-vincenty1975`: "Direct and inverse solutions of geodesics on the ellipsoid with application of nested equations",
    _Survey Review_, vol. 23, no. 176, pp. 88-93, 1975, doi:10.1179/sre.1975.23.176.88, and the copy at
    https://www.ngs.noaa.gov/PUBS_LIB/inverse.pdf.
  - [x] Task 2.4. `bib-danielsen1989`: "The area under the geodesic", _Survey Review_, vol. 30, no. 232, pp. 61-66, 1989,
    doi:10.1179/sre.1989.30.232.61.
  - [x] Task 2.5. `bib-snyder1987`: _Map Projections: A Working Manual_, USGS Professional Paper 1395, 1987, doi:10.3133/pp1395.
  - [x] Task 2.6. `bib-clenshaw1955`: "A note on the summation of Chebyshev series", _Mathematical Tables and Other Aids to Computation_, vol. 9,
    no. 51, pp. 118-120, 1955, doi:10.1090/S0025-5718-1955-0071856-0.
  - [x] Task 2.7. `bib-vermeille2002`: "Direct transformation from geocentric coordinates to geodetic coordinates", _Journal of Geodesy_,
    vol. 76, no. 9, pp. 451-454, 2002, doi:10.1007/s00190-002-0273-6. Source of the solution used by `Geodesic.astroid`.
  - Done: seven entries added to `reference.adoc` after `bib-geographiclib`. Documentation only; the site build is
    checked in Task 10.
- [x] Task 3. **Add one line to `CHANGELOG.md`**, under `[Unreleased]`, `### Changed` (use the existing heading): the geodesic page now
  explains its algorithms with equations, figures and references.
  - Done: one line added to `CHANGELOG.md` under `[Unreleased]`, `### Changed`.

### Group 2 — Parallelizable: no — Tasks 4 to 7 all edit `geodesic.adoc`

- [x] Task 4. **Write R1, R2 and R3** in `geodesic.adoc`, as new sections after "Stepping along a geodesic: `GeodesicLine`"
  - [x] Task 4.1. In "What a geodesic is", include `direct-inverse-problems.svg` and link the new sections. State once that `azi1`, `azi2` in
    the API are α₁, α₂ in the equations, and φ, λ are latitude and longitude. Equations are in radians; the GeographicLib
    methods convert from degrees. Replace the sentence "using series expansions in the ellipsoid flattening" with a link.
  - [x] Task 4.2. `[#ellipsoid]` "Geodesics on an ellipsoid" (R1), with `reduced-latitude.svg` and `auxiliary-sphere.svg`:
    ```
    b = a(1-f),  e^2 = f(2-f),  e'^2 = e^2/(1-e^2),  n = f/(2-f)
    \tan\beta = (1-f)\tan\varphi
    \sin\alpha_0 = \sin\alpha_1\cos\beta_1 = \sin\alpha_2\cos\beta_2
    k = e'\cos\alpha_0
    \frac{1}{b}\frac{ds}{d\sigma} = \sqrt{1+k^2\sin^2\sigma}
    \frac{d\lambda}{d\sigma} = \frac{d\omega}{d\sigma} - f\sin\alpha_0\frac{2-f}{1+(1-f)\sqrt{1+k^2\sin^2\sigma}}
    ```
    Table of WGS84 values (a, f from `Constants`; b = 6 356 752.314245 m, e² = 0.00669437999014, e'² = 0.00673949674228, n =
    0.00167922038638). Table pairing ellipsoid and sphere: φ/β, λ/ω, s/σ, α/α. Say that the sphere depends on α₀, so it is a
    device for each geodesic and not a map of the ellipsoid. `σ₁₂` is the `a12` of the API.
    Example: `getEquatorialAzimuth()` and `getEquatorialArc()` of `Geodesic.WGS84.line(40.0, 0.0, 30.0)`.
  - [x] Task 4.3. `[#integrals]` "Distance and longitude integrals" (R2):
    ```
    s = b I_1(\sigma),   \lambda = \omega - f\sin\alpha_0 I_3(\sigma)
    I_1 = \int_0^\sigma \sqrt{1+k^2\sin^2\sigma'} d\sigma',  I_2 = \int_0^\sigma \frac{d\sigma'}{\sqrt{1+k^2\sin^2\sigma'}}
    I_3 = \int_0^\sigma \frac{2-f}{1+(1-f)\sqrt{1+k^2\sin^2\sigma'}} d\sigma'
    \epsilon = \frac{\sqrt{1+k^2}-1}{\sqrt{1+k^2}+1} = \frac{k^2}{2(1+\sqrt{1+k^2})+k^2}      % second form: the one in the code
    I_j(\sigma) = A_j(\sigma + \sum_{l=1}^{L_j} C_{jl}\sin 2l\sigma),  L_1 = L_2 = 6, L_3 = 5
    A_1 = (1-\epsilon)^{-1}(1 + \epsilon^2/4 + \epsilon^4/64 + \epsilon^6/256)
    A_2 = (1+\epsilon)^{-1}(1 - 3\epsilon^2/4 - 7\epsilon^4/64 - 11\epsilon^6/256)
    A_3 = 1 - (1/2 - n/2)\epsilon - (1/4 + n/8 - 3n^2/8)\epsilon^2 - ...
    C_{31} = (1/4 - n/4)\epsilon + (1/8 - n^2/8)\epsilon^2 + ...
    \sigma = \tau + \sum_{l=1}^{6} C'_{1l}\sin 2l\tau,  \tau = s/(b A_1)
    ```
    Take `C1`, `C1'` and `C2` from `c1f`, `c1pf` and `c2f`: the last number of each row of coefficients is the denominator, and
    the others go from the highest power of ε² to the lowest. Order 6 in f. The errors are below 15 nm for WGS84 (Karney
    2011, section 9), with the table by |f| of the Javadoc of `Geodesic`. Polynomials use Horner (`GeoMath.polyval`), and
    sums use Clenshaw summation (`Geodesic.sinCosSeries`). Say why ε is used instead of k²: half as many terms.
    Example: `arcDirect` with the `a12` returned by `direct` reaches the same point and gives back s₁₂. It evaluates I1 directly,
    while `direct` needs the reverted series.
  - [x] Task 4.4. `[#direct-problem]` "Solving the direct problem" (R3), as numbered steps matching `lineInit` and `genPosition`: β₁; α₀, σ₁, ω₁ with
    ```
    \sigma = \operatorname{atan2}(\sin\beta, \cos\alpha\cos\beta),  \omega = \operatorname{atan2}(\sin\alpha_0\sin\sigma, \cos\sigma)
    \alpha_0 = \operatorname{atan2}(\sin\alpha_1\cos\beta_1, \sqrt{\cos^2\alpha_1 + \sin^2\alpha_1\sin^2\beta_1})
    \tau_1 = \sigma_1 + \sum C_{1l}\sin 2l\sigma_1,  \tau_2 = \tau_1 + \frac{s_{12}}{b A_1}
    \beta_2 = \operatorname{atan2}(\cos\alpha_0\sin\sigma_2, \sqrt{\cos^2\alpha_0\cos^2\sigma_2 + \sin^2\alpha_0})
    \alpha_2 = \operatorname{atan2}(\sin\alpha_0, \cos\alpha_0\cos\sigma_2),  \tan\varphi_2 = \tan\beta_2/(1-f)
    \lambda_{12} = \omega_{12} - f\sin\alpha_0 (I_3(\sigma_2) - I_3(\sigma_1))
    ```
    Then the Newton correction for |f| > 0.01, not used for WGS84:
    `\sigma_2 \leftarrow \sigma_2 - \frac{I_1(\sigma_2) - s_2/b}{\sqrt{1+k^2\sin^2\sigma_2}}`. There is no iteration for WGS84, and
    `GeodesicLine` keeps everything that depends only on point 1 and α₁. Example: Table 2 of the paper with `direct`, and the
    same with `destination` (radians, `Angle`), with the results as comments.
  - Done: R1 to R3 written in `geodesic.adoc`; equations checked against the code by reading (numeric check in Task 8).
- [x] Task 5. **Write R4 and R5** in `geodesic.adoc`, after the direct problem
  - [x] Task 5.1. `[#reduced-length]` "Reduced length and geodesic scales" (R5), before the inverse problem because Newton's method needs m₁₂,
    with `reduced-length-and-scale.svg`:
    ```
    \frac{d^2t}{ds^2} + K(s) t = 0,  K = \frac{1}{b^2(1+k^2\sin^2\sigma)^2}
    m_{12}: t(s_1)=0, t'(s_1)=1;   M_{12}: t(s_1)=1, t'(s_1)=0
    w_i = \sqrt{1+k^2\sin^2\sigma_i},   J_{12} = (I_1-I_2)(\sigma_2) - (I_1-I_2)(\sigma_1)
    m_{12}/b = w_2\cos\sigma_1\sin\sigma_2 - w_1\sin\sigma_1\cos\sigma_2 - \cos\sigma_1\cos\sigma_2 J_{12}
    M_{12} = \cos\sigma_{12} + \left(\frac{k^2(\sin^2\sigma_2-\sin^2\sigma_1)}{w_1+w_2}\sin\sigma_2 - \cos\sigma_2 J_{12}\right)\frac{\sin\sigma_1}{w_1}
    M_{21} = \cos\sigma_{12} - \left(\frac{k^2(\sin^2\sigma_2-\sin^2\sigma_1)}{w_1+w_2}\sin\sigma_1 - \cos\sigma_1 J_{12}\right)\frac{\sin\sigma_2}{w_2}
    \frac{dm_{12}}{ds_2} = M_{21},  \frac{dM_{12}}{ds_2} = -\frac{1-M_{12}M_{21}}{m_{12}}
    ```
    `M12` is the code form of Karney's eq. (39), rearranged to avoid cancellation. On a sphere m₁₂ = a sin σ₁₂ and M₁₂ = cos σ₁₂;
    on a plane m₁₂ = s₁₂ and M₁₂ = 1. Example: `inverse` with `REDUCED_LENGTH` and `GEODESIC_SCALE`, Barcelona to Paris.
  - [x] Task 5.2. `[#inverse-problem]` "Solving the inverse problem" (R4). Why it is harder: λ₁₂ is known but ω₁₂ is not, because it depends on α₀.
    Steps of `inverseInt`:
    - Canonical configuration: φ₁ ≤ 0, φ₁ ≤ φ₂ ≤ -φ₁, 0 ≤ λ₁₂ ≤ π, by swapping points and signs, undone at the end.
    - Meridional: φ₁ = -90° or λ₁₂ = 0 or 180°. α₁ = λ₁₂ and the distance is direct. For a prolate ellipsoid, the meridian is
      rejected when σ₁₂ ≥ 1 rad and m₁₂ < 0, because it is not the shortest path.
    - Equatorial: φ₁ = φ₂ = 0 and λ₁₂ ≤ (1-f)π (always when f ≤ 0). α₁ = π/2, s₁₂ = a λ₁₂, σ₁₂ = λ₁₂/(1-f), m₁₂ = b sin σ₁₂. Give the
      179° and 180° examples of "Checked values".
    - Starting guess (`inverseStart`): spherical triangle with
      `\alpha_1 = \operatorname{atan2}(\cos\beta_2\sin\omega_{12}, \cos\beta_1\sin\beta_2 - \sin\beta_1\cos\beta_2\cos\omega_{12})`, and
      `\omega_{12} = \lambda_{12}/((1-f)w_m)`, `w_m = \sqrt{1+e'^2\sin^2\beta_m}`, `\beta_m = (\beta_1+\beta_2)/2`, for short lines, or
      ω₁₂ = λ₁₂ otherwise. For really short lines this is already the answer: s₁₂ = b w_m σ₁₂.
    - Nearly antipodal points, with `antipodal-astroid.svg` (f > 0):
      ```
      x = \frac{\lambda_{12}-\pi}{f\pi A_3\cos\beta_1},  y = \frac{\beta_1+\beta_2}{f\pi A_3\cos^2\beta_1}
      \mu^4 + 2\mu^3 + (1-x^2-y^2)\mu^2 - 2y^2\mu - y^2 = 0
      \omega_{12} \approx \pi + f\pi A_3\cos\beta_1 \frac{x\mu}{1+\mu}
      ```
      μ is the positive root (`astroid`, solution of Vermeille 2002), and α₁ comes again from the spherical triangle. The code uses
      sin(β₁+β₂) for y, which is the same to first order. In the strip next to the cut (y ≈ 0, x > -1), α₁ =
      atan2(-x, -√(1-x²)). For f < 0 the roles of x and y are exchanged.
    - Newton iteration (`lambda12`): the hybrid problem (φ₁, φ₂, α₁) gives λ₁₂(α₁), and
      ```
      g(\alpha_1) = \lambda_{12}(\alpha_1) - \lambda_{12} = 0,   \alpha_1 \leftarrow \alpha_1 - g/g'
      \cos\alpha_2 = \frac{\sqrt{\cos^2\alpha_1\cos^2\beta_1 + (\cos^2\beta_2 - \cos^2\beta_1)}}{\cos\beta_2}
      \frac{d\lambda_{12}}{d\alpha_1} = \frac{m_{12}}{a}\frac{1}{\cos\alpha_2\cos\beta_2}
      ```
      and, when cos α₂ = 0, `-2\sqrt{1-e^2\cos^2\beta_1}/\sin\beta_1`.
    - Why it always converges: g has exactly one root in (0, π) and g' > 0 there. A bracket [α₁a, α₁b] is kept and shrunk at every
      evaluation. If g' ≤ 0 or the new α₁ leaves (0, π), the next estimate is the middle of the bracket; the same is done
      after 20 iterations (at most 83 in total). WGS84 needs 2 to 4 iterations typically, 16 at most (Karney 2013, section 7).
    - s₁₂ = b (I₁(σ₂) - I₁(σ₁)).
  - [x] Task 5.3. Example with the nearly antipodal case of Table 6 using `inverse`, and the same points with `distance`, `initialAzimuth` and
    `finalAzimuth` in radians, with the results as comments and a link to <<comparison>>.
  - Done: R4 and R5 written in `geodesic.adoc`.
- [x] Task 6. **Write R6 and R7** inside the existing sections "Polygon perimeter and area" and "Gnomonic projection"
  - [x] Task 6.1. Area (R6), with `area-under-geodesic.svg`:
    ```
    S_{12} = S(\sigma_2) - S(\sigma_1),   S(\sigma) = c^2\alpha + e^2a^2\cos\alpha_0\sin\alpha_0 I_4(\sigma)
    c^2 = \frac{a^2}{2} + \frac{b^2}{2}\frac{\tanh^{-1}e}{e},   A_0 = 4\pi c^2
    I_4(\sigma) = \sum_{l=0}^{5} C_{4l}\cos((2l+1)\sigma)
    C_{40} = (2/3 - 4n/15 + 8n^2/105 + ...) - (1/5 - 16n/35 + ...)\epsilon - ...
    \tan\frac{\alpha_2-\alpha_1}{2} = \frac{\sin\frac{\beta_1+\beta_2}{2}}{\cos\frac{\beta_2-\beta_1}{2}}\tan\frac{\omega_{12}}{2}
    ```
    The first term is the area on the sphere with the same area as the ellipsoid (c = 6 371 007.181 m), and the second one is the
    correction. The last equation is used when the points are not far apart, to keep precision in short edges. Cite Danielsen (1989) for the method and
    the addenda for the series in `n` and `ε`.
  - [x] Task 6.2. Polygons, with P the perimeter and A the area: `P = \sum s_{i,i+1}`; `A = -\sum S_{i,i+1}` for the counter-clockwise convention, because S₁₂ is
    positive for an eastward edge in the northern hemisphere. Each edge counts +1 or -1 if it crosses the prime meridian
    eastwards or westwards. An odd total means that the polygon encircles a pole, and A₀/2 is added or subtracted. The result
    is then reduced to (-A₀/2, A₀/2], or to [0, A₀) without `signedArea`. `Accumulator` keeps the sum as s + t, with
    `s = \operatorname{fl}(u+v)` and t the exact rounding error (`GeoMath.sum`). `pathLength` is P without the closing edge.
    `Geodesic.area` and `perimeter` build a `PolygonArea`. Add the results of the existing example as comments, and one example of a
    polygon around the pole.
  - [x] Task 6.3. Gnomonic (R7), with `gnomonic-projection.svg`:
    ```
    \rho = m_{12}/M_{12},  x = \rho\sin\alpha_1,  y = \rho\cos\alpha_1
    \frac{d\rho}{ds_{12}} = \frac{1}{M_{12}^2}
    \alpha_1 = \operatorname{atan2}(x,y),  s^{(0)} = a\arctan(\rho/a)
    s \leftarrow s - \left(\frac{m_{12}}{M_{12}} - \rho\right)M_{12}^2                          % \rho \le a
    s \leftarrow s - \left(\frac{1}{\rho} - \frac{M_{12}}{m_{12}}\right)m_{12}^2                % \rho > a
    ```
    `reverse` does at most 10 iterations, stops when the step is at most 0.01√ε_m · a (ε_m = 2⁻⁵², about 0.95 mm) and then evaluates the position once more; it
    returns `NaN` if it does not converge. Limit: M₁₂ > 0, otherwise x and y are `NaN`. Scales: 1/M₁₂² radial and 1/M₁₂ azimuthal
    (`getRk()` is M₁₂). Correct the current text, which suggests that only geodesics through the center are of interest: those
    are exactly straight, and the others are very nearly straight, with a deviation h/r ≤ (f/8)(r/a)³ (eq. 68). Add the results of the
    existing example and one beyond the horizon.
  - Done: R6 and R7 written inside the polygon and gnomonic sections of `geodesic.adoc`.
- [x] Task 7. **Write R8 and close the page**
  - [x] Task 7.1. `[#comparison]` "Comparison with simpler methods", before "Numerical building blocks":
    ```
    h = \sin^2\frac{\varphi_2-\varphi_1}{2} + \cos\varphi_1\cos\varphi_2\sin^2\frac{\lambda_{12}}{2},   s \approx 2R\arcsin\sqrt{h}
    ```
    with R = (2a+b)/3 and the errors of "Checked values", explained by the meridian radius of curvature: a(1-e²) = 6 335 439 m at the
    equator and a²/b = 6 399 594 m at the poles. Say the library does not offer it. Then Vincenty (1975), eqs. (10), (11) and (19), in the
    notation of the page:
    ```
    C = \frac{f}{16}\cos^2\alpha_0(4 + f(4-3\cos^2\alpha_0))
    \lambda_{12} = \omega_{12} - (1-C)f\sin\alpha_0(\sigma_{12} + C\sin\sigma_{12}(\cos2\sigma_m + C\cos\sigma_{12}(-1+2\cos^22\sigma_m)))
    s_{12} = b A(\sigma_{12} - \Delta\sigma)
    ```
    It is solved for ω₁₂ by fixed-point iteration from ω₁₂ = λ₁₂, which fails for nearly antipodal points because ω₁₂ goes over π. Table of
    methods: model, iteration, error, nearly antipodal points. State the values as measured for this page.
  - [x] Task 7.2. Example comparing `Geodesic.WGS84.distance` with a haversine written in the example, Barcelona to Paris.
  - [x] Task 7.3. Update `:description:`, `:keywords:`, the introduction and the final "References" list with the new entries. Mention
    `GeoMath.polyval`, `norm` and Clenshaw in "Numerical building blocks". Check that the anchors used by links exist, and
    that each algorithm section links to its sources with equation numbers.

  - Done: comparison section, haversine example, page attributes, introduction and references updated. Site builds with no
    warnings (documentation only: no tests, coverage or code-quality gates apply).

### Group 3 — Parallelizable: yes

- [x] Task 8. **Check the equations against the code** (AC3)
  - [x] Task 8.1. In a scratch directory outside the repository, write a Java program that transcribes the equations **from the page**, not from
    the code, and compile it against `target/classes` and `irurueta-units`. Compare with the API: A1, C1, C1', A2 and C2 against
    `a1m1f`, `c1f`, `c1pf`, `a2m1f` and `c2f` (protected: call them from a subclass); the integrals I1, I2 and I3 by numerical
    quadrature against the series; the direct problem of Table 2; the hybrid problem and its derivative in Tables 5 and 6; m₁₂, M₁₂ and
    M₂₁; S₁₂ of Table 7; the gnomonic example, both branches of `reverse`; the haversine and Vincenty values.
  - [x] Task 8.2. Fix the page wherever it disagrees. Never fix the code: if the code looks wrong, report it.
  - Done: scratch program outside the repository, 166 checks (2986 comparisons), all pass. Page fixed: azimuthal scale
    wording, eq. (68) is a limit bound, f < 0 astroid formulas, the sin(alpha1) <= 0 fallback and the `PolygonArea` NOTE.
    Code bugs found and left unfixed: `PolygonArea` crossings in `addEdge` and `testEdge`, `GeoMath.copysign` with +0.0.
- [x] Task 9. **Check the code examples** (AC5): extract every `[source,java]` block of the page into one scratch program, in order, with the needed
  imports. Compile it, run it, and compare the output with every value stated in the page. Fix the page if needed.
  - Done: 19 blocks extracted by script, compiled and run; 38 stated values, all match.

### Group 4 — Parallelizable: no — Task 11 needs the page fixed by Task 10

- [x] Task 10. **Build the site and look at it** (AC1, AC2, AC4, AC6)
  - [x] Task 10.1. Build into a scratch directory with `--log-failure-level=warn`: exit code 0 and no output. Check that there is no MathJax error
    (`merror`, `data-mjx-error`) and no unprocessed `stem:[` or `\(` in `geodesic.html` and `reference.html`.
  - [x] Task 10.2. Take screenshots of the whole built page with headless Chrome and look at them: equations rendered, figures legible, tables not
    broken by a `|`. Fix and repeat.
  - [x] Task 10.3. Read the page once from the top: each symbol is defined where it first appears, each section cites its source with equation
    numbers, and each `image::` has alternative text and an existing file. Check that the links of the new references answer.
  - Done: build with exit 0 and no output; no MathJax error or unprocessed macro; all anchors and images resolve. Fixed the
    Vincenty equation that overflowed, three labels of `gnomonic-projection.svg` on the plane outline and the broken
    literal of the Shewchuk entry. Publisher pages behind five DOIs answer 403/429 to curl; doi.org answers 302.
- [x] Task 11. **Final documentation pass** (AC-DOC): run `/iru-update-docs` for the uncommitted changes, limited to Markdown and Antora pages. Check
  that `index.adoc` and `README.md` are still right about the geodesic page. `git diff --stat develop -- src` must be empty, and
  `whats-new.adoc` unchanged.
  - Done: `/iru-update-docs` found nothing else to change; `index.adoc` and `README.md` are still right. No diff in `src`
    or `whats-new.adoc`.
