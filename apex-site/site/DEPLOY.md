# Putting the Apex Detailing website online

This folder (`site/`) is the whole website. It is plain files: no build step, nothing to install.
You can put it online for free with **Netlify** (easiest) or **GitHub Pages**.

Before you start:
- The `_qa` folder only holds test screenshots. You can delete it before uploading. (Search engines are told to ignore it anyway.)
- `DEPLOY.md` (this file) is harmless if it gets uploaded, but you can leave it out.

---

## Option 1: Netlify drag-and-drop (about 5 minutes)

1. Go to **netlify.com** and click **Sign up**. Signing up with an email address is fine.
2. After you log in, open **Sites** in the menu (it may be called **Projects**).
3. Look for the box that says **"Drag and drop your site output folder here"**. It may be under **Add new site > Deploy manually**.
4. On your computer, open the `apex-site` folder and drag the **`site`** folder (the folder itself, not the files inside one by one) onto that box.
5. Wait until it says **Published**. Netlify gives you a free address like `random-name-123.netlify.app`. Click it to check the site.
6. To give it a nicer free name: **Site configuration > Change site name** (for example `apex-detailing`, if it's free).
7. To update the site later: open the site in Netlify, go to **Deploys**, and drag the `site` folder onto the box at the bottom of the page again.

## Option 2: GitHub Pages (about 15 minutes)

1. Go to **github.com** and create a free account.
2. Click the **+** at the top right, then **New repository**.
   - Name it, for example, `apex-detailing`.
   - Choose **Public** (free GitHub Pages needs a public repository).
   - Tick **Add a README file**, then click **Create repository**.
3. In the new repository click **Add file > Upload files**.
4. Open the `site` folder on your computer, select **everything inside it** (`index.html`, `styles.css`, `app.js`, the `img` folder and the rest) and drag it all onto the upload page.
   `index.html` must end up at the top level of the repository, not inside a `site` folder.
5. Click **Commit changes** at the bottom.
6. Go to **Settings > Pages**. Under **Build and deployment**, set **Source** to **Deploy from a branch**, pick the **main** branch and the **/ (root)** folder, and click **Save**.
7. After a minute or two the page shows your address, like `https://yourname.github.io/apex-detailing/`. Open it to check.
8. To update the site later: upload the changed files the same way (**Add file > Upload files**) and commit. The site updates within a few minutes.

---

## After it's online: things only you can fill in

Every one of these is marked `TODO(owner)` in the files. Open the file in any text editor (Notepad, TextEdit in plain-text mode, or the "pencil" edit button on GitHub), make the change and upload again.

### 1. Make the quote form send you messages
Right now the form honestly tells visitors it isn't connected and asks them to call or text. To connect it, pick one:

**Formspree (works on any host):**
1. Sign up at **formspree.io** (there is a free plan) and create a new form.
2. Copy the form's endpoint. It looks like `https://formspree.io/f/abcdwxyz`.
3. In `app.js`, change the line near the top
   `const FORM_ENDPOINT = "";`
   to
   `const FORM_ENDPOINT = "https://formspree.io/f/abcdwxyz";`
4. Upload `app.js` again and send yourself a test quote. Formspree emails you the first submission to confirm.

**Netlify Forms (only if you host on Netlify):**
1. In `index.html`, find `<form id="q" name="quote" method="post" novalidate>` and add `data-netlify="true"` inside it:
   `<form id="q" name="quote" method="post" data-netlify="true" novalidate>`
2. In `app.js`, set `const FORM_ENDPOINT = "/";`
3. Upload the folder again. Submissions appear in Netlify under **Forms**; you can turn on email notifications there.

The "Text us instead" button works already: it opens the visitor's messaging app with your number and their details filled in.

### 2. Your domain (web address)
When you buy a domain (from a domain registrar such as Namecheap or Cloudflare) and connect it in Netlify (**Domain management**) or GitHub (**Settings > Pages > Custom domain**), replace `YOUR-DOMAIN` with it in:
- `index.html`: add the canonical link and `og:url` (see the comments near the top), and change `og-image.jpg` / `twitter:image` to the full address, e.g. `https://YOUR-DOMAIN/og-image.jpg`, so link previews show the picture.
- `index.html`, the structured data block: add `"url": "https://YOUR-DOMAIN/"` and make `"image"` the full address.
- `sitemap.xml`: replace `YOUR-DOMAIN`.
- `robots.txt`: add the `Sitemap:` line shown in the comment.

Then add the site to **Google Search Console** (free) and submit `https://YOUR-DOMAIN/sitemap.xml`.

### 3. Other details
- **Service area** (towns or counties you cover): footer "Where" in `index.html`, and `areaServed` in the structured data. Never add your home address.
- **Hours**: only if you set regular hours. The site says "By appointment" until then.
- **Email address**: only if you want one shown in the footer.
- **Instagram**: set `INSTAGRAM_URL` and `INSTAGRAM_HANDLE` at the top of `app.js`; the link appears in the "Our work" section.
- **Photos of your work**: put before/after photos in a new `img/work/` folder and add entries to the `WORK` list at the top of `app.js` (there's an example in the comment). Each pair becomes a before/after slider, and the "coming soon" message disappears.

### 4. Keep the photo credit
The car in the preview is a Creative Commons photo. The credit line in the footer must stay as long as that photo is used (this also covers the sharing image `og-image.jpg`, which is made from it).
