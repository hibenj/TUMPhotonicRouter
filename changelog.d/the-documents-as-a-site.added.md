- `scripts/build_site.py` builds the documents as a site with a navigation
  and a search (MkDocs with the Material theme, the new extra `site`), puts
  the generated reference beside them and follows every link of the built
  site; a link that leads nowhere ends the build. `.github/workflows/site.yml`
  builds it for a pull request that changes a document. The site is not
  published yet (issue 216).
