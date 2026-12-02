# Apex Detailing website: project memory

Everything decided so far. Read this before changing anything.

## The business
- **Name:** Apex Detailing.
- **Services:** detailing, colour-change wraps and paint protection film (PPF), ceramic window tint.
- **Fully mobile.** The owner has no shop. Never publish their home address. The site says "We come to your home or workplace."
- **Phone (call or text):** (681) 297-7706, link `tel:+16812977706`.
- **Not provided yet:** service area or town, email address, real hours. The site says "By appointment". Don't invent these; ask the owner.
- The owner is new to running a business and wants marketing help.

## Live preview
- Private Claude artifact: https://claude.ai/artifact/33nMbgrvzM338DhtBeF56b (slug `1095b748-fcb6-402c-a7d3-44613f0a5c54`).
- `index.html` in this folder is the published version. It is self-contained: images are inlined as data URIs because the artifact sandbox can taint canvas reads of separate files.

## Design
- Dark charcoal top section (`#1b1d20`) with kerb red (`#d7232f`) and white.
- Red-and-white racetrack kerb stripes between sections.
- Archivo font (expanded width for headings).
- Page sections in order: promo banner, nav, hero with live wrap preview, Services, Opening offers, How a booking works (red band), FAQ, Get a quote form, footer.
- No testimonials, reviews or credentials. None exist yet, and none should be invented.

## Hero wrap preview
- A real photo of a white BMW M2 (G87) by Elise240SX, from Wikimedia Commons, CC BY-SA 4.0.
  - Source: https://commons.wikimedia.org/wiki/File:2023_BMW_M2_in_Alpine_White,_front_left,_2024-10-06.jpg
  - The footer credit line must stay while this photo is used.
  - Edits: cut out, BMW roundels and the M2 grille badge removed, recoloured live.
- `tools/prep.py source/m2-alpine-white-elise240sx.jpg img` rebuilds two files:
  - `img/car.webp`: the cutout.
  - `img/maps.png`: R = paint weight, G = region id × 40 (1 roof, 2 hood, 3 mirrors, 4 racing stripes), B = glass weight.
  - The polygons are hand-traced in photo pixel coordinates. A new photo needs new polygons.
- In-page JS recolours paint pixels on a canvas while keeping the photo's shading.
  - Films: gloss, satin, matte, metallic, colour shift, chrome, carbon fibre.
  - Coverage: full wrap, roof, hood, racing stripes, mirrors, chrome delete. Chrome delete has no visual effect because this car already has black trim.
  - "Your car's paint" sets the colour of unwrapped parts.
  - The tint slider has five steps: 5%, 20%, 35%, 50% and none.
- 22 wrap colours (see `colours` in the script).

## Prices (set by Claude at the owner's request; car or small SUV)
Detailing (+$40 for large SUVs, trucks and vans):
- Maintenance wash $79
- Full interior and exterior $249
- One-step paint correction $449
- Ceramic coating, 3 year $799

Wraps and PPF:
- Roof or hood $350
- Chrome delete $395
- Full colour-change wrap from $2,800
- Full body PPF $4,995
- PPF from $1,195 (mentioned in the card text)

Wrap preview coverage prices:
- Full $2,800, roof $350, hood $350, racing stripes $450, mirrors $150, chrome delete $395.
- Film price factors: gloss 1, satin 1.07, matte 1.14, metallic 1.1, colour shift 1.4, chrome 2.2, carbon fibre 1.25.

Window tint:
- Front two windows $119
- Full car, ceramic $299
- Windshield heat film $229
- Windshield sun strip $59

## Offers (the owner may change these)
| Offer | Code | Details |
|---|---|---|
| Grand opening | OPEN20 | 20% off any detail package, through January 31 |
| Wrap and tint bundle | BUNDLE | Tint $149 instead of $299 with any full wrap or full PPF |
| Refer a friend | REFERRAL | $25 off each for the customer and the friend |
| Maintenance club | CLUB | $59/month for a monthly wash (normally $79), plus 10% off everything else |

The "Claim offer" buttons prefill the promo code field in the quote form.

## Known gaps
- The quote form is not connected to anything. On submit it tells the visitor to call or text instead. It needs a form service chosen by the owner, such as Formspree or Netlify Forms.
- No hosting or domain yet.
- No service area, so local SEO is weak.
- No real photos of the owner's own work yet.

## History
- The unslop Claude Code plugin is installed at project scope (`.claude/settings.json`). `/reload-plugins` doesn't work over a remote connection, so it hasn't been used yet.
- vidIQ image credits were 0 on 2026-12-02 and refill on 2026-12-13.
