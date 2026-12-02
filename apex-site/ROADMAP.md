# Apex Detailing: roadmap

Read `NOTES.md` first. Each workstream has its own files so the two can run in parallel without conflicts.

## Ground rules for everyone
- **Never invent business facts:** no address, service area, email, hours, reviews, testimonials, certifications, years in business or customer counts. Where one is needed, use an HTML comment `<!-- TODO(owner): ... -->` in code, or a clearly marked `[OWNER: ...]` placeholder in marketing docs, and list it in your report.
- **Keep what's agreed:** the prices, offers, phone number and photo credit in `NOTES.md` stay as they are.
- **Keep the design:** the look and voice stay as described in `NOTES.md`. No emoji icons, no purple gradients, no slogans.
- **Don't** commit, push, publish or call external paid services. The lead reviews and commits.

## Workstream A: production website (files: `apex-site/site/**`)
Turn the single-file preview into a deployable static site in `apex-site/site/`. Leave `apex-site/index.html` untouched; it is the artifact version.

1. **Split the files:** `site/index.html`, `site/styles.css`, `site/app.js`, `site/img/car.webp`, `site/img/maps.png` (copy from `apex-site/img`).
   - On a real host same-origin images don't taint the canvas, so load them by relative URL.
   - Keep an inline fallback: if `getImageData` throws, hide the canvas and show the plain photo.
2. **SEO and sharing:**
   - Meta description, canonical placeholder (TODO), Open Graph and Twitter tags.
   - `og-image.jpg` at 1200×630 made from the car cutout on the dark background with the business name. Generate it with Python/PIL; no external services.
   - SVG favicon of the existing logo mark.
   - `robots.txt`, `sitemap.xml` (domain TODO).
3. **Structured data:** `AutoWash`/`LocalBusiness` JSON-LD.
   - Include the name, telephone, priceRange, and an `OfferCatalog` of the services with prices.
   - No address (mobile business). areaServed is a TODO.
4. **Quote form that works once the owner picks a service:**
   - `action` points at a Formspree-style endpoint read from one constant `FORM_ENDPOINT` in `app.js`, empty by default.
   - Empty endpoint: keep today's honest "not connected, call or text" message.
   - Endpoint set: POST with fetch, then show a success or error message.
   - Add a "Text us instead" link that uses `sms:+16812977706` with a prefilled body built from the form fields.
5. **New "Our work" gallery section** between Offers and Process:
   - An honest empty state: "Photos of our first jobs are coming soon. Follow along on Instagram" (handle TODO).
   - A data array in `app.js` that, when filled with before/after image pairs, renders a before/after slider for each. Leave the array empty.
6. **Accessibility and performance:**
   - Keyboard focus for all controls, `aria-pressed` on toggles, alt text.
   - `prefers-reduced-motion` respected.
   - Lazy-load anything below the fold.
   - The canvas render must stay under 50 ms on a laptop: measure it in Playwright and report the number.
7. **Deploy notes:** `site/DEPLOY.md` with step-by-step instructions for GitHub Pages and for Netlify drag-and-drop, written for a beginner.
8. **Verify with Playwright** (preinstalled; don't run `playwright install`):
   - Serve `site/` with `python3 -m http.server`.
   - At 1280 and 390 wide: no console errors, no horizontal scroll, and the canvas recolours when a swatch is clicked (compare pixel data before and after).
   - Save screenshots to `apex-site/site/_qa/`.

## Workstream B: marketing kit (files: `apex-site/marketing/**`)
Plain-English, ready-to-paste material for a brand-new mobile detailer. Use only the facts in `NOTES.md`.

1. `google-business-profile.md`: step-by-step setup for a service-area business (hide the address), category suggestions, a 750-character business description, services list with prices, and the first five Google posts.
2. `social-launch-plan.md`: a 4-week Instagram/TikTok/Facebook plan, three posts a week. Include captions, hashtags (local ones marked TODO), and shot lists for before/after videos.
3. `scripts-and-templates.md`:
   - Text-message templates: quote reply, booking confirmation, day-before reminder, after-job review request, referral ask.
   - A phone call script.
   - Replies to "that's too expensive".
4. `print.md`: business card text (front and back), door-hanger and flyer copy featuring the OPEN20 offer, and a QR code plan.
5. `pricing-and-offers-guide.md`:
   - How to use the four offers without losing money.
   - When to raise prices.
   - Rough material cost per service (marked as typical industry estimates for the owner to confirm) and the resulting margin at the site's prices. Show your arithmetic.
6. `launch-checklist.md`: an ordered checklist from today to the first 10 customers (legal and insurance reminders marked "check your state", the GBP, the website, social, reviews).

## Lead review (after A and B)
- Read every changed file, re-run the Playwright checks, spot-check prices and offers against `NOTES.md`, and check that no invented facts slipped in.
- Fix or send back problems, then commit and push to `claude/lucid-johnson-n337n0`.
