# frozen_string_literal: true

require "cgi"

# kramdown (math_engine: nil) copies the TeX source verbatim into the HTML.
# TeX legitimately contains "<", ">" and "&" (comparisons, alignment), which the
# browser would otherwise parse as markup — a "<b" inside a formula opens a <b>
# element and wrecks the rest of the article.
#
# Escape the bodies of the math wrappers after rendering; browsers decode the
# entities back into text, which is exactly what KaTeX wants.
Jekyll::Hooks.register %i[documents pages], :post_render do |doc|
  next unless doc.output

  doc.output = doc.output.gsub(%r{(<div class="kdmath">)(.*?)(</div>)}m) do
    "#{Regexp.last_match(1)}#{CGI.escapeHTML(Regexp.last_match(2))}#{Regexp.last_match(3)}"
  end

  doc.output = doc.output.gsub(%r{(<span class="kdmath">)(.*?)(</span>)}m) do
    "#{Regexp.last_match(1)}#{CGI.escapeHTML(Regexp.last_match(2))}#{Regexp.last_match(3)}"
  end
end
